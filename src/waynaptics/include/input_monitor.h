#ifndef WAYNAPTICS_INPUT_MONITOR_H
#define WAYNAPTICS_INPUT_MONITOR_H

#include <glib.h>
#include <string>
#include <vector>

class ScrollInterceptor;

struct MonitoredDevice {
    int fd;
    guint watch_id;
    std::string path;
    std::string name;
    bool is_keyboard;
};

class InputMonitor {
public:
    InputMonitor();
    ~InputMonitor();

    void set_scroll_interceptor(ScrollInterceptor *interceptor);
    void set_touchpad_path(const std::string &path);
    void set_touchpad_phys(const std::string &phys);
    void set_interrupt_on_key(bool enabled);

    bool start();
    void shutdown();

private:
    enum DeviceClass { DEV_MOUSE, DEV_KEYBOARD, DEV_TOUCHPAD, DEV_IGNORED };

    DeviceClass classify_device(int fd);
    bool should_exclude(int fd, const std::string &path);

    static gboolean on_input_event(GIOChannel *ch, GIOCondition cond, gpointer data);

    ScrollInterceptor *interceptor_ = nullptr;
    std::string touchpad_path_;
    std::string touchpad_phys_;
    bool interrupt_on_key_ = false;
    std::vector<MonitoredDevice> devices_;
};

#endif
