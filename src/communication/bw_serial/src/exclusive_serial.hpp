#pragma once

#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <cerrno>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>

namespace bw_serial::exclusive_serial
{
// serial_driver in Humble hides its native handle. Locate the actual open
// descriptor by character device number (also covers /dev/bw_chassis aliases).
// Never open a second descriptor: closing a probe can toggle modem signals.
inline dev_t device_number(const std::string & path)
{
    struct stat st{};
    if (::stat(path.c_str(), &st) != 0) {
        throw std::system_error(errno, std::generic_category(), path);
    }
    if (!S_ISCHR(st.st_mode)) {
        throw std::runtime_error(path + " is not a character device");
    }
    return st.st_rdev;
}

inline int find_owner(dev_t device, bool opened)
{
    namespace fs = std::filesystem;
    const auto self = std::to_string(::getpid());
    int own_fd = -1;
    for (const auto & proc : fs::directory_iterator("/proc")) {
        const auto pid = proc.path().filename().string();
        if (pid.find_first_not_of("0123456789") != std::string::npos) continue;
        std::error_code ec;
        fs::directory_iterator it(proc.path() / "fd", ec), end;
        // Other users' fd tables can be hidden. TIOCEXCL below prevents
        // later unprivileged opens. Processes can exit during this scan.
        if (ec && pid != self && (ec == std::errc::permission_denied ||
                                   ec == std::errc::no_such_process ||
                                   ec == std::errc::no_such_file_or_directory)) continue;
        if (ec) throw std::system_error(ec, "cannot inspect tty owners");
        for (; it != end; ++it) {
            struct stat st{};
            if (::stat(it->path().c_str(), &st) != 0) {
                const int err = errno;
                if (err == ENOENT || err == ESRCH || (pid != self && err == EACCES)) continue;
                throw std::system_error(err, std::generic_category(), "cannot inspect tty fd");
            }
            if (!S_ISCHR(st.st_mode) || st.st_rdev != device) continue;
            if (!opened || pid != self || own_fd >= 0) {
                throw std::runtime_error("serial device already held by PID " + pid);
            }
            own_fd = std::stoi(it->path().filename().string());
        }
    }
    if (opened && own_fd < 0) throw std::runtime_error("serial driver fd not found");
    return own_fd;
}

inline void claim(dev_t device)
{
    const int fd = find_owner(device, true);
    if (::flock(fd, LOCK_EX | LOCK_NB) < 0 || ::ioctl(fd, TIOCEXCL) < 0) {
        throw std::system_error(errno, std::generic_category(), "cannot claim serial device");
    }
    try {
        int exclusive = 0;
        if (::ioctl(fd, TIOCGEXCL, &exclusive) < 0) {
            throw std::system_error(errno, std::generic_category(), "cannot query tty exclusivity");
        }
        if (!exclusive || find_owner(device, true) != fd) {
            throw std::runtime_error("serial device exclusivity not confirmed");
        }
        // Some tty drivers expose the total number of opens, even for
        // processes whose /proc entries aren't readable by this account.
        const auto count_path = "/sys/dev/char/" + std::to_string(major(device)) + ":" +
            std::to_string(minor(device)) + "/count";
        if (std::filesystem::exists(count_path)) {
            std::ifstream count(count_path);
            int users = 0;
            if (!(count >> users) || users != 1) {
                throw std::runtime_error("serial device has no unique owner");
            }
        }
    } catch (...) {
        ::ioctl(fd, TIOCNXCL);
        throw;
    }
    // Both locks live on the driver's handle until its close / last tty close.
}
}  // namespace bw_serial::exclusive_serial
