#include "include/input_monitor.h"
#include "include/scroll_interceptor.h"

#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <linux/input.h>
#include <libevdev/libevdev.h>

InputMonitor::InputMonitor() = default;

InputMonitor::~InputMonitor() {
    shutdown();
}

void InputMonitor::set_scroll_interceptor(ScrollInterceptor *interceptor) {
    interceptor_ = interceptor;
}

void InputMonitor::set_touchpad_path(const std::string &path) {
    touchpad_path_ = path;
}

void InputMonitor::set_touchpad_phys(const std::string &phys) {
    touchpad_phys_ = phys;
}

bool InputMonitor::should_exclude(int fd, const std::string &path) {
    if (path == touchpad_path_)
        return true;

    char name[256] = {0};
    if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) >= 0) {
        if (strstr(name, "waynaptics") != nullptr)
            return true;
    }

    if (!touchpad_phys_.empty()) {
        char phys[256] = {0};
        if (ioctl(fd, EVIOCGPHYS(sizeof(phys)), phys) >= 0) {
            if (touchpad_phys_ == phys)
                return true;
        }
    }

    return false;
}

void InputMonitor::set_interrupt_on_key(bool enabled) {
    interrupt_on_key_ = enabled;
}

InputMonitor::DeviceClass InputMonitor::classify_device(int fd) {
    struct libevdev *dev = nullptr;
    if (libevdev_new_from_fd(fd, &dev) < 0)
        return DEV_IGNORED;

    DeviceClass cls = DEV_IGNORED;

    if (libevdev_has_event_type(dev, EV_ABS) &&
        libevdev_has_event_code(dev, EV_ABS, ABS_MT_POSITION_X)) {
        cls = DEV_TOUCHPAD;
    } else if (libevdev_has_event_type(dev, EV_REL) &&
               libevdev_has_event_code(dev, EV_REL, REL_X) &&
               libevdev_has_event_type(dev, EV_KEY) &&
               libevdev_has_event_code(dev, EV_KEY, BTN_LEFT)) {
        cls = DEV_MOUSE;
    } else if (libevdev_has_event_type(dev, EV_KEY) &&
               libevdev_has_event_code(dev, EV_KEY, KEY_A)) {
        cls = DEV_KEYBOARD;
    }

    libevdev_free(dev);
    return cls;
}

bool InputMonitor::start() {
    DIR *dir = opendir("/dev/input");
    if (!dir) {
        fprintf(stderr, "InputMonitor: cannot open /dev/input\n");
        return false;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (strncmp(entry->d_name, "event", 5) != 0)
            continue;

        std::string path = std::string("/dev/input/") + entry->d_name;
        int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0)
            continue;

        if (should_exclude(fd, path)) {
            close(fd);
            continue;
        }

        DeviceClass cls = classify_device(fd);
        if (cls == DEV_IGNORED || cls == DEV_TOUCHPAD) {
            close(fd);
            continue;
        }

        if (cls == DEV_KEYBOARD && !interrupt_on_key_) {
            close(fd);
            continue;
        }

        char name[256] = {0};
        ioctl(fd, EVIOCGNAME(sizeof(name)), name);

        GIOChannel *channel = g_io_channel_unix_new(fd);
        g_io_channel_set_encoding(channel, nullptr, nullptr);
        g_io_channel_set_buffered(channel, FALSE);

        MonitoredDevice mdev;
        mdev.fd = fd;
        mdev.path = path;
        mdev.name = name;
        mdev.is_keyboard = (cls == DEV_KEYBOARD);
        mdev.watch_id = g_io_add_watch(channel,
            static_cast<GIOCondition>(G_IO_IN | G_IO_ERR | G_IO_HUP),
            on_input_event, this);
        g_io_channel_unref(channel);

        devices_.push_back(std::move(mdev));

        const char *type_str = (cls == DEV_MOUSE) ? "mouse" : "keyboard";
        fprintf(stderr, "InputMonitor: watching %s [%s] as %s\n",
                path.c_str(), name, type_str);
    }

    closedir(dir);

    fprintf(stderr, "InputMonitor: monitoring %zu devices\n", devices_.size());
    return true;
}

void InputMonitor::shutdown() {
    for (auto &dev : devices_) {
        if (dev.watch_id)
            g_source_remove(dev.watch_id);
        if (dev.fd >= 0)
            close(dev.fd);
    }
    devices_.clear();
}

gboolean InputMonitor::on_input_event(GIOChannel *ch, GIOCondition cond, gpointer data) {
    auto *self = static_cast<InputMonitor *>(data);

    int fd = g_io_channel_unix_get_fd(ch);

    if (cond & (G_IO_ERR | G_IO_HUP)) {
        for (auto &dev : self->devices_) {
            if (dev.fd == fd) {
                fprintf(stderr, "InputMonitor: device disconnected: %s\n", dev.path.c_str());
                close(dev.fd);
                dev.fd = -1;
                dev.watch_id = 0;
                break;
            }
        }
        return FALSE;
    }

    struct input_event ev;
    while (read(fd, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev))) {
        if (ev.type == EV_SYN)
            continue;

        if (!self->interceptor_)
            continue;

        if (ev.type == EV_REL && (ev.code == REL_X || ev.code == REL_Y)) {
            self->interceptor_->interrupt(INTERRUPT_MOUSE_MOTION);
        } else if (ev.type == EV_KEY && ev.value == 1) {
            if (ev.code == BTN_LEFT || ev.code == BTN_RIGHT || ev.code == BTN_MIDDLE) {
                self->interceptor_->interrupt(INTERRUPT_CLICK);
            } else if (self->interrupt_on_key_ && ev.code >= KEY_ESC && ev.code <= KEY_MICMUTE) {
                self->interceptor_->interrupt(INTERRUPT_CLICK);
            }
        }
    }

    return TRUE;
}
