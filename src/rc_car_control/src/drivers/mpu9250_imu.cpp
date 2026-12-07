#include "robot/drivers/mpu9250_imu.hpp"

#include <bit>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <limits>
#include <numbers>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <utility>

namespace robot::drivers
{
namespace
{
constexpr std::uint8_t RegPowerManagement1 = 0x6B;
constexpr std::uint8_t RegPowerManagement2 = 0x6C;
constexpr std::uint8_t RegWhoAmI = 0x75;
constexpr std::uint8_t RegSampleRateDivider = 0x19;
constexpr std::uint8_t RegConfig = 0x1A;
constexpr std::uint8_t RegGyroConfig = 0x1B;
constexpr std::uint8_t RegAccelConfig = 0x1C;
constexpr std::uint8_t RegAccelConfig2 = 0x1D;
constexpr std::uint8_t RegInterruptPinConfig = 0x37;
constexpr std::uint8_t RegAccelOutput = 0x3B;

constexpr std::uint8_t Ak8963Address = 0x0C;
constexpr std::uint8_t Ak8963RegWhoAmI = 0x00;
constexpr std::uint8_t Ak8963RegStatus1 = 0x02;
constexpr std::uint8_t Ak8963RegData = 0x03;
constexpr std::uint8_t Ak8963RegControl1 = 0x0A;
constexpr std::uint8_t Ak8963RegSensitivity = 0x10;
constexpr std::uint8_t Ak8963WhoAmI = 0x48;
constexpr std::uint8_t Mpu9250WhoAmI = 0x71;
constexpr std::uint8_t ResetBit = 0x80;
constexpr std::uint8_t BypassEnableBit = 0x02;
constexpr float Gravity = 9.80665F;
constexpr float DegreesToRadians = std::numbers::pi_v<float> / 180.0F;
constexpr float TemperatureSensitivity = 333.87F;
constexpr float TemperatureOffsetCelsius = 21.0F;

bool valid_accel_range(int range_g)
{
    return range_g == 2 || range_g == 4 || range_g == 8 || range_g == 16;
}

bool valid_gyro_range(int range_dps)
{
    return range_dps == 250 || range_dps == 500 || range_dps == 1000 ||
           range_dps == 2000;
}
} // namespace

Mpu9250Imu::Mpu9250Imu(robot::hal::IClock& clock, Config cfg)
    : m_clock(clock), cfg_(cfg)
{
}

Mpu9250Imu::~Mpu9250Imu()
{
    close();
}

void Mpu9250Imu::close() noexcept
{
    if (fd_i2c_ >= 0)
    {
        ::close(fd_i2c_);
        fd_i2c_ = -1;
    }
    m_healthy = false;
}

bool Mpu9250Imu::open_i2c()
{
    if (fd_i2c_ >= 0)
    {
        return true;
    }

    const std::string path = "/dev/i2c-" + std::to_string(cfg_.i2c_bus);
    fd_i2c_ = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    return fd_i2c_ >= 0;
}

bool Mpu9250Imu::i2c_write_reg(std::uint8_t dev_addr, std::uint8_t reg, std::uint8_t val)
{
    if (!open_i2c() || ::ioctl(fd_i2c_, I2C_SLAVE, dev_addr) < 0)
    {
        return false;
    }

    const std::uint8_t bytes[]{reg, val};
    for (int attempt = 0; attempt < cfg_.i2c_retries; ++attempt)
    {
        const ssize_t written = ::write(fd_i2c_, bytes, sizeof(bytes));
        if (written == static_cast<ssize_t>(sizeof(bytes)))
        {
            return true;
        }
        if (written < 0 && errno == EINTR)
        {
            --attempt;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return false;
}

bool Mpu9250Imu::i2c_read_regs(
    std::uint8_t dev_addr, std::uint8_t reg, std::uint8_t* buf, std::size_t len)
{
    if (len == 0 || !open_i2c() || ::ioctl(fd_i2c_, I2C_SLAVE, dev_addr) < 0)
    {
        return false;
    }

    bool register_selected = false;
    for (int attempt = 0; attempt < cfg_.i2c_retries; ++attempt)
    {
        const ssize_t written = ::write(fd_i2c_, &reg, sizeof(reg));
        if (written == static_cast<ssize_t>(sizeof(reg)))
        {
            register_selected = true;
            break;
        }
        if (written < 0 && errno == EINTR)
        {
            --attempt;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if (!register_selected)
    {
        return false;
    }

    for (int attempt = 0; attempt < cfg_.i2c_retries; ++attempt)
    {
        const ssize_t received = ::read(fd_i2c_, buf, len);
        if (received == static_cast<ssize_t>(len))
        {
            return true;
        }
        if (received < 0 && errno == EINTR)
        {
            --attempt;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return false;
}

float Mpu9250Imu::accel_fsr_to_scale(int fsr_g)
{
    switch (fsr_g)
    {
    case 2:
        return Gravity / 16384.0F;
    case 4:
        return Gravity / 8192.0F;
    case 8:
        return Gravity / 4096.0F;
    case 16:
        return Gravity / 2048.0F;
    default:
        return 0.0F;
    }
}

float Mpu9250Imu::gyro_fsr_to_scale(int fsr_dps)
{
    switch (fsr_dps)
    {
    case 250:
        return DegreesToRadians / 131.0F;
    case 500:
        return DegreesToRadians / 65.5F;
    case 1000:
        return DegreesToRadians / 32.8F;
    case 2000:
        return DegreesToRadians / 16.4F;
    default:
        return 0.0F;
    }
}

std::int16_t Mpu9250Imu::be16(const std::uint8_t* bytes)
{
    const auto value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[0]) << 8U) |
        static_cast<std::uint16_t>(bytes[1]));
    return std::bit_cast<std::int16_t>(value);
}

bool Mpu9250Imu::apply_default_config()
{
    std::uint8_t gyro_config{};
    switch (cfg_.gyro_fsr_dps)
    {
    case 250:
        gyro_config = 0x00;
        break;
    case 500:
        gyro_config = 0x08;
        break;
    case 1000:
        gyro_config = 0x10;
        break;
    case 2000:
        gyro_config = 0x18;
        break;
    default:
        return false;
    }

    std::uint8_t accel_config{};
    switch (cfg_.accel_fsr_g)
    {
    case 2:
        accel_config = 0x00;
        break;
    case 4:
        accel_config = 0x08;
        break;
    case 8:
        accel_config = 0x10;
        break;
    case 16:
        accel_config = 0x18;
        break;
    default:
        return false;
    }

    return i2c_write_reg(cfg_.mpu_addr, RegSampleRateDivider, cfg_.smplrt_div) &&
           i2c_write_reg(cfg_.mpu_addr, RegConfig, static_cast<std::uint8_t>(cfg_.dlpf_cfg)) &&
           i2c_write_reg(cfg_.mpu_addr, RegGyroConfig, gyro_config) &&
           i2c_write_reg(cfg_.mpu_addr, RegAccelConfig, accel_config) &&
           i2c_write_reg(cfg_.mpu_addr, RegAccelConfig2, static_cast<std::uint8_t>(cfg_.dlpf_cfg)) &&
           i2c_write_reg(cfg_.mpu_addr, RegInterruptPinConfig, BypassEnableBit);
}

bool Mpu9250Imu::setup_ak8963()
{
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    std::uint8_t who_am_i{};
    if (!i2c_read_regs(Ak8963Address, Ak8963RegWhoAmI, &who_am_i, 1) ||
        who_am_i != Ak8963WhoAmI ||
        !i2c_write_reg(Ak8963Address, Ak8963RegControl1, 0x00))
    {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    if (!i2c_write_reg(Ak8963Address, Ak8963RegControl1, 0x0F))
    {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!read_ak8963_adjustment() ||
        !i2c_write_reg(Ak8963Address, Ak8963RegControl1, 0x00))
    {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    if (!i2c_write_reg(Ak8963Address, Ak8963RegControl1, 0x16))
    {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return true;
}

bool Mpu9250Imu::read_ak8963_adjustment()
{
    std::uint8_t sensitivity[3]{};
    if (!i2c_read_regs(Ak8963Address, Ak8963RegSensitivity, sensitivity, sizeof(sensitivity)))
    {
        return false;
    }

    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        const float adjustment =
            (static_cast<float>(sensitivity[axis]) - 128.0F) / 256.0F + 1.0F;
        mag_scale_[axis] = adjustment * (4912.0F / 32760.0F);
    }
    return true;
}

bool Mpu9250Imu::read_ak8963_raw(std::int16_t out[3], std::uint8_t& status)
{
    if (!i2c_read_regs(Ak8963Address, Ak8963RegStatus1, &status, 1) || (status & 0x01U) == 0)
    {
        return false;
    }

    std::uint8_t bytes[7]{};
    if (!i2c_read_regs(Ak8963Address, Ak8963RegData, bytes, sizeof(bytes)) ||
        (bytes[6] & 0x08U) != 0)
    {
        return false;
    }

    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        const auto value = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(bytes[axis * 2 + 1]) << 8U) |
            static_cast<std::uint16_t>(bytes[axis * 2]));
        out[axis] = std::bit_cast<std::int16_t>(value);
    }
    return true;
}

Result<void> Mpu9250Imu::initialize()
{
    if (m_healthy)
    {
        return {};
    }
    if (cfg_.i2c_bus < 0 || cfg_.mpu_addr > 0x7F || cfg_.i2c_retries <= 0 ||
        cfg_.init_delay_ms < 0 || cfg_.dlpf_cfg < 0 || cfg_.dlpf_cfg > 7 ||
        !valid_accel_range(cfg_.accel_fsr_g) || !valid_gyro_range(cfg_.gyro_fsr_dps))
    {
        return std::unexpected(Error{
            Module::Imu,
            ErrorCode::InvalidArgument,
            "Invalid MPU-9250 configuration"});
    }

    const auto fail = [this](ErrorCode code, std::string message) -> Result<void>
    {
        close();
        return std::unexpected(Error{Module::Imu, code, std::move(message)});
    };

    if (!open_i2c())
    {
        return std::unexpected(Error{
            Module::Imu,
            ErrorCode::DeviceNotFound,
            "Failed to open I2C device /dev/i2c-" + std::to_string(cfg_.i2c_bus) +
                ": " + std::strerror(errno)});
    }
    if (!i2c_write_reg(cfg_.mpu_addr, RegPowerManagement1, ResetBit))
    {
        return fail(ErrorCode::IoFailure, "Failed to reset MPU-9250");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.init_delay_ms));

    if (!i2c_write_reg(cfg_.mpu_addr, RegPowerManagement1, 0x01) ||
        !i2c_write_reg(cfg_.mpu_addr, RegPowerManagement2, 0x00))
    {
        return fail(ErrorCode::IoFailure, "Failed to wake MPU-9250");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    std::uint8_t who_am_i{};
    if (!i2c_read_regs(cfg_.mpu_addr, RegWhoAmI, &who_am_i, 1))
    {
        return fail(ErrorCode::IoFailure, "Failed to read MPU-9250 WHO_AM_I");
    }
    if (who_am_i != Mpu9250WhoAmI)
    {
        return fail(ErrorCode::DeviceNotFound, "MPU-9250 WHO_AM_I did not match 0x71");
    }
    if (!apply_default_config())
    {
        return fail(ErrorCode::IoFailure, "Failed to configure MPU-9250 registers");
    }

    accel_scale_ = accel_fsr_to_scale(cfg_.accel_fsr_g);
    gyro_scale_ = gyro_fsr_to_scale(cfg_.gyro_fsr_dps);
    if (cfg_.use_internal_ak8963 && !setup_ak8963())
    {
        return fail(ErrorCode::DeviceNotFound, "Failed to initialize MPU-9250 AK8963 magnetometer");
    }

    m_healthy = true;
    return {};
}

Result<ImuSample> Mpu9250Imu::read()
{
    if (!m_healthy)
    {
        return std::unexpected(Error{
            Module::Imu,
            ErrorCode::NotInitialized,
            "MPU-9250 is not initialized"});
    }

    std::uint8_t bytes[14]{};
    if (!i2c_read_regs(cfg_.mpu_addr, RegAccelOutput, bytes, sizeof(bytes)))
    {
        m_healthy = false;
        return std::unexpected(Error{
            Module::Imu,
            ErrorCode::IoFailure,
            "Failed to read MPU-9250 accelerometer and gyroscope registers"});
    }

    const std::int16_t raw_accel_x = be16(&bytes[0]);
    const std::int16_t raw_accel_y = be16(&bytes[2]);
    const std::int16_t raw_accel_z = be16(&bytes[4]);
    const std::int16_t raw_temperature = be16(&bytes[6]);
    const std::int16_t raw_gyro_x = be16(&bytes[8]);
    const std::int16_t raw_gyro_y = be16(&bytes[10]);
    const std::int16_t raw_gyro_z = be16(&bytes[12]);

    ImuSample sample;
    sample.timestamp = m_clock.monotonic_time_ms();
    sample.accel.x = static_cast<double>(raw_accel_x) * accel_scale_;
    sample.accel.y = static_cast<double>(raw_accel_y) * accel_scale_;
    sample.accel.z = static_cast<double>(raw_accel_z) * accel_scale_;
    sample.gyro.x = static_cast<double>(raw_gyro_x) * gyro_scale_;
    sample.gyro.y = static_cast<double>(raw_gyro_y) * gyro_scale_;
    sample.gyro.z = static_cast<double>(raw_gyro_z) * gyro_scale_;
    sample.temperature_c =
        static_cast<double>(raw_temperature) / TemperatureSensitivity + TemperatureOffsetCelsius;

    if (cfg_.use_internal_ak8963)
    {
        std::uint8_t status{};
        std::int16_t raw_magnetometer[3]{};
        if (read_ak8963_raw(raw_magnetometer, status))
        {
            sample.mag.x = static_cast<double>(raw_magnetometer[0]) * mag_scale_[0];
            sample.mag.y = static_cast<double>(raw_magnetometer[1]) * mag_scale_[1];
            sample.mag.z = static_cast<double>(raw_magnetometer[2]) * mag_scale_[2];
        }
        else
        {
            const double unavailable = std::numeric_limits<double>::quiet_NaN();
            sample.mag = {unavailable, unavailable, unavailable};
        }
    }

    return sample;
}

bool Mpu9250Imu::is_healthy() const noexcept
{
    return m_healthy;
}

} // namespace robot::drivers
