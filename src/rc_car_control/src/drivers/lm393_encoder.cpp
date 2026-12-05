// src/drivers/lm393_encoder.cpp
#include "robot/drivers/lm393_encoder.hpp"

#include <gpiod.hpp>
#include <chrono>
#include <exception>

namespace robot::drivers
{
    using HardwareResult = std::expected<gpiod::line, std::string>;

    HardwareResult setup_gpio_line(robot::config::EncoderConfig &cfg) noexcept
    {

        if (cfg.line >= 32)
        {
            return std::unexpected("Invalid GPIO pin number: " + std::to_string(cfg.line));
        }

        // Wrap gpiod calls that may throw into a try/catch and convert exceptions to error_code.
        try
        {
            gpiod::chip chip{cfg.gpio_chip};
            gpiod::line line = chip.get_line(cfg.line);
            line.request({cfg.line_name, gpiod::line_request::EVENT_RISING_EDGE, 0});
            return HardwareResult{std::move(line)};
        }
        catch (const std::system_error &e)
        {
            return std::unexpected("System error occurred: " + std::string(e.what()));
        }
        catch (const std::exception &e)
        {
            // map generic exception -> appropriate error_code (adjust mapping as needed)
            return std::unexpected("Unexpected error occurred: " + std::string(e.what()));
        }
        catch (...)
        {
            return std::unexpected("Unknown error occurred");
        }
    }

    struct Lm393Encoder::Impl
    {
        robot::config::EncoderConfig cfg{};
        Tick ticks{0};
        EncoderTick last_tick{};
        bool healthy{false};
        gpiod::line line;
    };

    Lm393Encoder::Lm393Encoder(robot::config::EncoderConfig cfg)
        : cfg_(std::move(cfg)), impl_(std::make_unique<Impl>())
    {
        impl_->cfg = cfg_;
    }

    Lm393Encoder::~Lm393Encoder() = default;

    Result<void> Lm393Encoder::initialize()
    {
        // Initialize hardware safely using C++23 features
        HardwareResult result = setup_gpio_line(impl_->cfg);

        if (!result)
        {
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::IoFailure,
                "Failed to initialize GPIO line: " + result.error()});
        }

        impl_->line = std::move(result.value()); // move ownership of the line into impl_
        impl_->healthy = true;
        return {};
    }

    Result<EncoderTick> Lm393Encoder::read()
    {
        if (!is_healthy())
        {
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::NotInitialized,
                "Encoder is not initialized"});
        }

        try
        {
            while (impl_->line.event_wait(std::chrono::milliseconds::zero()))
            {
                const auto event = impl_->line.event_read();
                ++impl_->ticks;

                const auto stamp_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(event.timestamp).count();
                impl_->last_tick = EncoderTick{
                    .stamp = static_cast<Timestamp>(stamp_ms),
                    .ticks = impl_->ticks};
            }
        }
        catch (const std::exception& e)
        {
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::IoFailure,
                "Failed to read encoder GPIO events: " + std::string(e.what())});
        }

        return impl_->last_tick;
    }

    bool Lm393Encoder::is_healthy() const noexcept
    {
        return impl_ && impl_->healthy;
    }

    Tick Lm393Encoder::ticks() const noexcept
    {
        return impl_ ? impl_->ticks : 0;
    }

} // namespace robot::drivers