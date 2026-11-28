#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <limits>
#include <memory>
#include <string>

#include <librealsense2/rs.hpp>

namespace {
void write_error(char* err_buf, int err_len, const char* msg) {
    if (err_buf == nullptr || err_len <= 0) {
        return;
    }
    std::snprintf(err_buf, static_cast<std::size_t>(err_len), "%s", msg ? msg : "unknown error");
}

void copy_info(char* dst, std::size_t dst_len, const rs2::device& dev, rs2_camera_info key) {
    if (dst == nullptr || dst_len == 0) {
        return;
    }
    if (dev.supports(key)) {
        const char* val = dev.get_info(key);
        std::snprintf(dst, dst_len, "%s", val ? val : "");
    } else {
        dst[0] = '\0';
    }
}

double monotonic_seconds() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

struct RsHandle {
    rs2::pipeline pipe;
    rs2::align align;
    int width;
    int height;
    double depth_scale_m;

    RsHandle(rs2::pipeline&& p, int w, int h, double scale)
        : pipe(std::move(p)), align(RS2_STREAM_COLOR), width(w), height(h), depth_scale_m(scale) {}
};
}  // namespace

struct B601RsDeviceInfo {
    char serial[64];
    char name[128];
    char product_line[64];
    char firmware[64];
    char usb_type[32];
};

struct B601RsIntrinsics {
    int width;
    int height;
    double fx;
    double fy;
    double cx;
    double cy;
    double coeffs[5];
    double depth_scale_m;
};

extern "C" int b601_rs_list_devices(B601RsDeviceInfo* out_devices, int max_devices,
                                    char* err_buf, int err_len) {
    if (max_devices < 0 || (max_devices > 0 && out_devices == nullptr)) {
        write_error(err_buf, err_len, "invalid device output buffer");
        return -1;
    }
    try {
        rs2::context ctx;
        auto devices = ctx.query_devices();
        const int count = static_cast<int>(devices.size());
        const int limit = std::min(count, max_devices);
        for (int i = 0; i < limit; ++i) {
            auto dev = devices[i];
            auto& entry = out_devices[i];
            std::memset(&entry, 0, sizeof(B601RsDeviceInfo));
            copy_info(entry.serial, sizeof(entry.serial), dev, RS2_CAMERA_INFO_SERIAL_NUMBER);
            copy_info(entry.name, sizeof(entry.name), dev, RS2_CAMERA_INFO_NAME);
            copy_info(entry.product_line, sizeof(entry.product_line), dev, RS2_CAMERA_INFO_PRODUCT_LINE);
            copy_info(entry.firmware, sizeof(entry.firmware), dev, RS2_CAMERA_INFO_FIRMWARE_VERSION);
            copy_info(entry.usb_type, sizeof(entry.usb_type), dev, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);
        }
        return count;
    } catch (const rs2::error& e) {
        write_error(err_buf, err_len, e.what());
        return -1;
    } catch (const std::exception& e) {
        write_error(err_buf, err_len, e.what());
        return -1;
    }
}

extern "C" void* b601_rs_open(const char* serial, int width, int height, int fps,
                              B601RsIntrinsics* out_intrinsics, char* err_buf, int err_len) {
    if (width <= 0 || height <= 0 || fps <= 0) {
        write_error(err_buf, err_len, "invalid stream geometry or fps");
        return nullptr;
    }
    try {
        rs2::pipeline pipe;
        rs2::config cfg;
        if (serial != nullptr && serial[0] != '\0') {
            cfg.enable_device(serial);
        }
        cfg.enable_stream(RS2_STREAM_COLOR, width, height, RS2_FORMAT_RGB8, fps);
        cfg.enable_stream(RS2_STREAM_DEPTH, width, height, RS2_FORMAT_Z16, fps);

        rs2::pipeline_profile profile = pipe.start(cfg);
        auto depth_sensor = profile.get_device().first<rs2::depth_sensor>();
        const double scale = static_cast<double>(depth_sensor.get_depth_scale());

        auto color_stream = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
        const rs2_intrinsics intr = color_stream.get_intrinsics();

        if (out_intrinsics != nullptr) {
            out_intrinsics->width = intr.width;
            out_intrinsics->height = intr.height;
            out_intrinsics->fx = static_cast<double>(intr.fx);
            out_intrinsics->fy = static_cast<double>(intr.fy);
            out_intrinsics->cx = static_cast<double>(intr.ppx);
            out_intrinsics->cy = static_cast<double>(intr.ppy);
            for (int i = 0; i < 5; ++i) {
                out_intrinsics->coeffs[i] = static_cast<double>(intr.coeffs[i]);
            }
            out_intrinsics->depth_scale_m = scale;
        }

        auto handle = std::make_unique<RsHandle>(std::move(pipe), intr.width, intr.height, scale);
        return handle.release();
    } catch (const rs2::error& e) {
        write_error(err_buf, err_len, e.what());
        return nullptr;
    } catch (const std::exception& e) {
        write_error(err_buf, err_len, e.what());
        return nullptr;
    }
}

extern "C" int b601_rs_grab(void* raw_handle, int timeout_ms, unsigned char* rgb_out,
                            float* depth_m_out, double* hw_timestamp_ms_out,
                            double* host_monotonic_s_out, char* err_buf, int err_len) {
    if (raw_handle == nullptr || rgb_out == nullptr || depth_m_out == nullptr) {
        write_error(err_buf, err_len, "null handle or output buffer");
        return -1;
    }
    auto* handle = static_cast<RsHandle*>(raw_handle);
    try {
        rs2::frameset frames = handle->pipe.wait_for_frames(static_cast<unsigned int>(std::max(1, timeout_ms)));
        const double host_ts = monotonic_seconds();
        rs2::frameset aligned = handle->align.process(frames);
        rs2::video_frame color = aligned.get_color_frame();
        rs2::depth_frame depth = aligned.get_depth_frame();
        if (!color || !depth) {
            write_error(err_buf, err_len, "aligned frameset missing color or depth frame");
            return -1;
        }
        const int cw = color.get_width();
        const int ch = color.get_height();
        const int dw = depth.get_width();
        const int dh = depth.get_height();
        if (cw != handle->width || ch != handle->height || dw != handle->width || dh != handle->height) {
            write_error(err_buf, err_len, "frame dimensions changed unexpectedly");
            return -1;
        }
        const std::size_t pixels = static_cast<std::size_t>(handle->width) * static_cast<std::size_t>(handle->height);
        std::memcpy(rgb_out, color.get_data(), pixels * 3);

        const auto* raw_depth = reinterpret_cast<const std::uint16_t*>(depth.get_data());
        const double scale = handle->depth_scale_m;
        const float nan_val = std::numeric_limits<float>::quiet_NaN();
        for (std::size_t i = 0; i < pixels; ++i) {
            depth_m_out[i] = (raw_depth[i] == 0) ? nan_val : static_cast<float>(static_cast<double>(raw_depth[i]) * scale);
        }
        if (hw_timestamp_ms_out != nullptr) {
            *hw_timestamp_ms_out = color.get_timestamp();
        }
        if (host_monotonic_s_out != nullptr) {
            *host_monotonic_s_out = host_ts;
        }
        return 0;
    } catch (const rs2::error& e) {
        write_error(err_buf, err_len, e.what());
        return -1;
    } catch (const std::exception& e) {
        write_error(err_buf, err_len, e.what());
        return -1;
    }
}

extern "C" void b601_rs_close(void* raw_handle) {
    if (raw_handle == nullptr) {
        return;
    }
    auto* handle = static_cast<RsHandle*>(raw_handle);
    try {
        handle->pipe.stop();
    } catch (...) {
    }
    delete handle;
}
