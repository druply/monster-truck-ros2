#include "robot/drivers/lm393_encoder.hpp"

#include <gpiod.hpp>

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace robot::drivers
{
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
        if (impl_->healthy)
        {
            return {};
        }
        if (impl_->cfg.gpio_chip.empty())
        {
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::InvalidArgument,
                "GPIO chip path must not be empty"});
        }

        try
        {
            gpiod::chip chip{impl_->cfg.gpio_chip};
            auto line = chip.get_line(impl_->cfg.line);
            line.request({
                impl_->cfg.line_name,
                gpiod::line_request::EVENT_RISING_EDGE,
                0});

            impl_->line = std::move(line);
            impl_->healthy = true;
            return {};
        }
        catch (const std::exception& e)
        {
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::IoFailure,
                "Failed to initialize GPIO line " + std::to_string(impl_->cfg.line) +
                    " on " + impl_->cfg.gpio_chip + ": " + e.what()});
        }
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
            impl_->healthy = false;
            std::string message = "Failed to read encoder GPIO events: " + std::string(e.what());
            try
            {
                impl_->line.release();
            }
            catch (const std::exception& release_error)
            {
                message += "; failed to release GPIO line: " + std::string(release_error.what());
            }
            return std::unexpected(Error{
                Module::Encoder,
                ErrorCode::IoFailure,
                std::move(message)});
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
