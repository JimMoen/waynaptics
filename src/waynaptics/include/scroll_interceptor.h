#ifndef WAYNAPTICS_SCROLL_INTERCEPTOR_H
#define WAYNAPTICS_SCROLL_INTERCEPTOR_H

#include "output_backend.h"
#include <cstdint>
#include <glib.h>

// immediate stop: CLICK, NEW_SCROLL, TOUCHPAD_MOTION
// brake over brake_duration_ms: MOUSE_MOTION
enum InterruptType {
    INTERRUPT_CLICK,
    INTERRUPT_NEW_SCROLL,
    INTERRUPT_TOUCHPAD_MOTION,
    INTERRUPT_MOUSE_MOTION,
};

struct ScrollSample {
    double value;
    double increment;
    int scroll_type;
    uint64_t timestamp_us;
};

class ScrollInterceptor {
public:
    ScrollInterceptor();
    ~ScrollInterceptor();

    void set_output_backend(OutputBackend *backend);
    void set_damping(double damping);
    void set_brake_duration_ms(int ms);
    void set_min_emit_hires(int val);
    void set_linear_decel_ms(int ms);
    void set_linear_stop_hires(int val);
    void set_interrupt_on_key(bool enabled);
    void set_enabled(bool enabled);
    void set_scroll_factor(double factor);

    void on_scroll_event(int scroll_type, double value, double increment);
    void on_pointer_motion();
    void interrupt(InterruptType type);
    void shutdown();

    bool enabled() const { return enabled_; }
    bool interrupt_on_key() const { return interrupt_on_key_; }

private:
    enum State { IDLE, SCROLLING, MOMENTUM, BRAKING, LINEAR_DECEL };

    void add_sample(int scroll_type, double value, double increment, uint64_t ts);
    double compute_velocity() const;
    void start_momentum();
    void stop_momentum();
    void reset_idle_timer();
    void cancel_idle_timer();

    static gboolean momentum_tick(gpointer data);
    static gboolean idle_timeout(gpointer data);

    static constexpr int RING_SIZE = 8;
    ScrollSample ring_buffer_[RING_SIZE] = {};
    int ring_head_ = 0;
    int ring_count_ = 0;

    State state_ = IDLE;
    uint64_t last_scroll_time_us_ = 0;

    // velocity in hi-res units/sec, scroll_type_ for momentum direction
    double velocity_ = 0.0;
    int scroll_type_ = 0;
    double scroll_increment_ = 1.0;
    guint momentum_timer_id_ = 0;
    guint idle_timer_id_ = 0;
    uint64_t last_momentum_tick_us_ = 0;

    double brake_velocity_start_ = 0.0;
    uint64_t brake_start_us_ = 0;
    double hires_accum_ = 0.0;

    // v(t) = v_enter - deceleration * t, deceleration chosen so v reaches 0 in ~128ms
    double linear_decel_ = 0.0;

    double damping_ = 0.95;
    int momentum_interval_ms_ = 1;
    int idle_timeout_ms_ = 40;
    int brake_duration_ms_ = 50;
    int min_emit_hires_ = 120;
    int linear_decel_ms_ = 376;
    int linear_stop_hires_ = 7;
    bool interrupt_on_key_ = false;
    bool enabled_ = true;
    double scroll_factor_ = 1.0;

    OutputBackend *backend_ = nullptr;
};

extern ScrollInterceptor *g_scroll_interceptor;

#endif
