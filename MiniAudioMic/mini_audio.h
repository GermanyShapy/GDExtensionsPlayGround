#ifndef MINI_AUDIO_HPP
#define MINI_AUDIO_HPP

#include <godot_cpp/classes/node2d.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/geometry2d.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/math.hpp>
#include <mutex>
#include <algorithm>
#include <vector>
#include <atomic>
#include <cstdint>

#include <stdlib.h>
#include <stdio.h>
#include "miniaudio.h"
#include "kiss_fft.h"

using namespace godot;

class MiniAudio : public Node2D {
	GDCLASS(MiniAudio, Node2D);

protected:
	static void _bind_methods();


public:
    std::vector<float> fft_buffer;
    int fft_size = 512;
    std::vector<float> channel_peaks;
	MiniAudio();
	~MiniAudio();

    bool start_audio();
    void stop_audio();
    float get_sample();
    Vector2 get_magnitude(float from_hz, float to_hz, int mode);
    int get_sample_int();
    void set_microphone(int index);
    int get_microphone();
    int get_sample_rate();
    int get_channels();
    String get_device_name();
    PackedStringArray get_device_names();

    void clear_buffer();


    // Diagnostics: how far the capture stream sits behind the wall clock.
    // A healthy stream stays near zero; a stream that lost periods keeps
    // growing because miniaudio never catches up on overrun. The baseline is
    // the first delivered period, so startup latency is not counted as drift.
    double get_stream_lag_ms();
    // int64_t, not long long: Godot binds int64_t, and on LP64 Linux/macOS
    // long long is a distinct type from int64_t (long), which fails to bind.
    int64_t get_received_frames();

    std::atomic<int64_t> total_frames_received{0};
    std::atomic<float> latest_sample_value{0.0f};
    std::atomic<bool> stream_running{false};
    // 0 means "no baseline yet": written by the audio thread on its first
    // period and read by the main thread, hence atomic.
    std::atomic<double> stream_start_ms{0.0};

    void init_microphone();
    bool device_is_ready();
private:
    bool has_device = false;
    // Guard ma_device_stop/uninit so a failed start cannot double-free the
    // device (the retry path in the GDScript watchdog relies on this).
    bool device_ready = false;
    ma_context context;
    ma_result result;
    ma_device_config deviceConfig;
    ma_device device;
    int selected_id = -1;
    ma_device_id selected_device_id;
};

#endif 
