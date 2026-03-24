#include "include/scroll_interceptor.h"
#include "include/synshared.h"

#include <cstdio>
#include <cmath>
#include <algorithm>

ScrollInterceptor *g_scroll_interceptor = nullptr;

extern bool g_verbose_mouse_events;

ScrollInterceptor::ScrollInterceptor() = default;

ScrollInterceptor::~ScrollInterceptor() {
    shutdown();
}

void ScrollInterceptor::set_output_backend(OutputBackend *backend) { backend_ = backend; }
void ScrollInterceptor::set_damping(double damping) {
    if (damping <= 0.0 || damping >= 1.0) {
        fprintf(stderr, "warning: --momentum-damping must be in (0, 1), got %.3f, using 0.95\n", damping);
        damping_ = 0.95;
    } else {
        damping_ = damping;
    }
}
void ScrollInterceptor::set_brake_duration_ms(int ms) { brake_duration_ms_ = ms; }
void ScrollInterceptor::set_min_emit_hires(int val) { min_emit_hires_ = val; }
void ScrollInterceptor::set_linear_decel_ms(int ms) { linear_decel_ms_ = ms; }
void ScrollInterceptor::set_linear_stop_hires(int val) { linear_stop_hires_ = val; }
void ScrollInterceptor::set_interrupt_on_key(bool enabled) { interrupt_on_key_ = enabled; }
void ScrollInterceptor::set_enabled(bool enabled) { enabled_ = enabled; }
void ScrollInterceptor::set_scroll_factor(double factor) { scroll_factor_ = factor; }

void ScrollInterceptor::shutdown() {
    stop_momentum();
    cancel_idle_timer();
    state_ = IDLE;
    velocity_ = 0.0;
    ring_count_ = 0;
    ring_head_ = 0;
}

void ScrollInterceptor::add_sample(int scroll_type, double value, double increment, uint64_t ts) {
    ring_buffer_[ring_head_] = {value, increment, scroll_type, ts};
    ring_head_ = (ring_head_ + 1) % RING_SIZE;
    if (ring_count_ < RING_SIZE)
        ring_count_++;
}

double ScrollInterceptor::compute_velocity() const {
    if (ring_count_ < 2)
        return 0.0;

    int newest_idx = (ring_head_ - 1 + RING_SIZE) % RING_SIZE;
    const ScrollSample &newest = ring_buffer_[newest_idx];

    int count = std::min(ring_count_, 4);
    int oldest_idx = (ring_head_ - count + RING_SIZE) % RING_SIZE;
    const ScrollSample &oldest = ring_buffer_[oldest_idx];

    double dt_us = static_cast<double>(newest.timestamp_us - oldest.timestamp_us);
    if (dt_us <= 0.0)
        return 0.0;

    double total_hires = 0.0;
    for (int i = 0; i < count; i++) {
        int idx = (oldest_idx + i) % RING_SIZE;
        const ScrollSample &s = ring_buffer_[idx];
        if (s.increment != 0.0)
            total_hires += (s.value / s.increment) * 120.0;
    }

    double dt_sec = dt_us / 1e6;
    return total_hires / dt_sec;
}

void ScrollInterceptor::on_scroll_event(int scroll_type, double value, double increment) {
    if (!enabled_ || !backend_)
        return;

    if (value == 0.0)
        return;

    uint64_t now = static_cast<uint64_t>(g_get_monotonic_time());

    if (state_ == MOMENTUM || state_ == BRAKING || state_ == LINEAR_DECEL) {
        if (state_ == LINEAR_DECEL) {
            interrupt(INTERRUPT_NEW_SCROLL);
        } else {
            bool same_direction = (scroll_type == scroll_type_) &&
                                  ((value > 0) == (velocity_ > 0));
            if (same_direction) {
                stop_momentum();
                cancel_idle_timer();
            } else {
                interrupt(INTERRUPT_NEW_SCROLL);
            }
        }
    }

    state_ = SCROLLING;
    add_sample(scroll_type, value, increment, now);
    last_scroll_time_us_ = now;
    scroll_type_ = scroll_type;
    scroll_increment_ = increment;

    reset_idle_timer();

    backend_->post_scroll(scroll_type, value, increment);
}

void ScrollInterceptor::on_pointer_motion() {
    if (state_ == MOMENTUM || state_ == BRAKING || state_ == LINEAR_DECEL) {
        if (g_verbose_mouse_events)
            fprintf(stderr, "[MOMENTUM] pointer_motion interrupt in state=%d\n", state_);
        interrupt(INTERRUPT_TOUCHPAD_MOTION);
    }
}

void ScrollInterceptor::interrupt(InterruptType type) {
    if (state_ == IDLE)
        return;

    if (type == INTERRUPT_MOUSE_MOTION && brake_duration_ms_ > 0 && state_ == MOMENTUM) {
        brake_velocity_start_ = velocity_;
        brake_start_us_ = static_cast<uint64_t>(g_get_monotonic_time());
        state_ = BRAKING;
        return;
    }

    stop_momentum();
    cancel_idle_timer();
    velocity_ = 0.0;
    ring_count_ = 0;
    ring_head_ = 0;
    state_ = IDLE;
}

void ScrollInterceptor::reset_idle_timer() {
    cancel_idle_timer();
    idle_timer_id_ = g_timeout_add(idle_timeout_ms_, idle_timeout, this);
}

void ScrollInterceptor::cancel_idle_timer() {
    if (idle_timer_id_) {
        g_source_remove(idle_timer_id_);
        idle_timer_id_ = 0;
    }
}

gboolean ScrollInterceptor::idle_timeout(gpointer data) {
    auto *self = static_cast<ScrollInterceptor *>(data);
    self->idle_timer_id_ = 0;

    double vel = self->compute_velocity();
    double hires_per_8ms = std::abs(vel) * (8.0 / 1000.0) * self->scroll_factor_;
    if (g_verbose_mouse_events)
        fprintf(stderr, "[MOMENTUM] idle_timeout: velocity=%.2f, hires_per_8ms=%.1f, ring_count=%d\n",
                vel, hires_per_8ms, self->ring_count_);
    if (hires_per_8ms >= self->min_emit_hires_) {
        self->velocity_ = vel;
        self->start_momentum();
        if (g_verbose_mouse_events)
            fprintf(stderr, "[MOMENTUM] started: velocity=%.2f type=%d\n",
                    self->velocity_, self->scroll_type_);
    } else {
        self->state_ = IDLE;
        self->ring_count_ = 0;
        self->ring_head_ = 0;
        if (g_verbose_mouse_events)
            fprintf(stderr, "[MOMENTUM] velocity too low, staying IDLE\n");
    }

    return G_SOURCE_REMOVE;
}

void ScrollInterceptor::start_momentum() {
    state_ = MOMENTUM;
    uint64_t now = static_cast<uint64_t>(g_get_monotonic_time());
    last_momentum_tick_us_ = now;
    hires_accum_ = 0.0;
    momentum_timer_id_ = g_timeout_add(momentum_interval_ms_, momentum_tick, this);
}

void ScrollInterceptor::stop_momentum() {
    if (momentum_timer_id_) {
        g_source_remove(momentum_timer_id_);
        momentum_timer_id_ = 0;
    }
}

gboolean ScrollInterceptor::momentum_tick(gpointer data) {
    auto *self = static_cast<ScrollInterceptor *>(data);

    uint64_t now = static_cast<uint64_t>(g_get_monotonic_time());
    double dt_us = static_cast<double>(now - self->last_momentum_tick_us_);
    double dt_ms = dt_us / 1000.0;
    self->last_momentum_tick_us_ = now;

    if (self->state_ == LINEAR_DECEL) {
        double sign = (self->velocity_ > 0) ? 1.0 : -1.0;
        self->velocity_ -= sign * self->linear_decel_ * (dt_ms / 1000.0);

        if (sign * self->velocity_ <= 0.0) {
            self->momentum_timer_id_ = 0;
            self->velocity_ = 0.0;
            self->state_ = IDLE;
            self->ring_count_ = 0;
            self->ring_head_ = 0;
            return G_SOURCE_REMOVE;
        }

        double delta_hires = self->velocity_ * (dt_ms / 1000.0) * self->scroll_factor_;
        self->hires_accum_ += delta_hires;

        int emit_hires = static_cast<int>(self->hires_accum_);
        if (emit_hires != 0) {
            if (std::abs(emit_hires) < self->linear_stop_hires_) {
                if (g_verbose_mouse_events)
                    fprintf(stderr, "[MOMENTUM] linear stop: hires=%d < %d\n",
                            emit_hires, self->linear_stop_hires_);
                self->momentum_timer_id_ = 0;
                self->velocity_ = 0.0;
                self->state_ = IDLE;
                self->ring_count_ = 0;
                self->ring_head_ = 0;
                return G_SOURCE_REMOVE;
            }
            self->hires_accum_ -= emit_hires;

            if (g_verbose_mouse_events)
                fprintf(stderr, "[MOMENTUM] linear: vel=%.1f hires=%d\n",
                        self->velocity_, emit_hires);

            self->backend_->post_momentum_scroll(self->scroll_type_, emit_hires);
        }

        return G_SOURCE_CONTINUE;
    }

    if (self->state_ == MOMENTUM) {
        self->velocity_ *= std::pow(self->damping_, dt_ms / 16.0);
    } else if (self->state_ == BRAKING) {
        double elapsed_us = static_cast<double>(now - self->brake_start_us_);
        double brake_total_us = self->brake_duration_ms_ * 1000.0;
        double ratio = 1.0 - elapsed_us / brake_total_us;
        self->velocity_ = self->brake_velocity_start_ * std::max(0.0, ratio);
    }

    if (self->velocity_ == 0.0) {
        self->momentum_timer_id_ = 0;
        self->state_ = IDLE;
        self->ring_count_ = 0;
        self->ring_head_ = 0;
        return G_SOURCE_REMOVE;
    }

    double hires_per_8ms = std::abs(self->velocity_) * (8.0 / 1000.0) * self->scroll_factor_;
    if (hires_per_8ms < self->min_emit_hires_ * 1.5) {
        self->linear_decel_ = std::abs(self->velocity_) / (self->linear_decel_ms_ / 1000.0);
        self->state_ = LINEAR_DECEL;
        self->hires_accum_ = 0.0;

        if (g_verbose_mouse_events)
            fprintf(stderr, "[MOMENTUM] entering linear decel: vel=%.1f decel=%.1f\n",
                    self->velocity_, self->linear_decel_);

        return G_SOURCE_CONTINUE;
    }

    if (self->backend_) {
        double delta_hires = self->velocity_ * (dt_ms / 1000.0) * self->scroll_factor_;
        self->hires_accum_ += delta_hires;

        int emit_hires = static_cast<int>(self->hires_accum_);
        if (std::abs(emit_hires) >= self->min_emit_hires_) {
            self->hires_accum_ -= emit_hires;

            if (g_verbose_mouse_events)
                fprintf(stderr, "[MOMENTUM] tick: vel=%.1f hires=%d accum=%.2f\n",
                        self->velocity_, emit_hires, self->hires_accum_);

            self->backend_->post_momentum_scroll(self->scroll_type_, emit_hires);
        }
    }

    return G_SOURCE_CONTINUE;
}
