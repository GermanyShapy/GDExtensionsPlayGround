
#include "mini_audio.h"

#include <godot_cpp/variant/packed_byte_array.hpp>
#include <cstring>
#include <chrono>

using namespace godot;

static double now_ms() {
	using namespace std::chrono;
	return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// Convert a NUL-terminated byte string to a Godot String, decoding it as UTF-8.
// NOTE: godot-cpp's String(const char *) constructor decodes the input as
// Latin-1 (byte-per-codepoint), which corrupts any non-ASCII content (e.g.
// Chinese device names such as "麦克风"). MiniAudio always provides device
// names as UTF-8, so we must decode explicitly as UTF-8 here.
static String string_from_utf8(const char *p_bytes) {
	PackedByteArray bytes;
	const size_t len = p_bytes != nullptr ? strlen(p_bytes) : 0;
	bytes.resize((int64_t)len);
	if (len > 0) {
		memcpy(bytes.ptrw(), p_bytes, len);
	}
	return bytes.get_string_from_utf8();
}


inline void data_callback(ma_device* pDevice, void* pOutput, const void* pInput, ma_uint32 frameCount) {
    MiniAudio* self = (MiniAudio*)pDevice->pUserData;
    if (!pInput) return;

    const float* input = (const float*)pInput;
    ma_uint32 channels = pDevice->capture.channels;
    ma_uint32 total = frameCount * channels;

    if (self->fft_buffer.size() != self->fft_size * channels)
        self->fft_buffer.resize(self->fft_size * channels, 0.0f);

    if (total < self->fft_buffer.size()) {
        memmove(self->fft_buffer.data(), self->fft_buffer.data() + total,
                (self->fft_buffer.size() - total) * sizeof(float));
        memcpy(self->fft_buffer.data() + (self->fft_buffer.size() - total),
               input, total * sizeof(float));
    } else {
        memcpy(self->fft_buffer.data(), input + (total - self->fft_buffer.size()),
               self->fft_buffer.size() * sizeof(float));
    }

    if (self->channel_peaks.size() != channels)
        self->channel_peaks.resize(channels, 0.0f);

    for (ma_uint32 ch = 0; ch < channels; ch++)
        self->channel_peaks[ch] = 0.0f;

    for (ma_uint32 i = 0; i < total; i++) {
        float v = fabsf(input[i]);
        int ch = i % channels;
        if (v > self->channel_peaks[ch]) self->channel_peaks[ch] = v;
    }

    float peak = *std::max_element(self->channel_peaks.begin(), self->channel_peaks.end());

    self->latest_sample_value.store(peak, std::memory_order_relaxed);
    const int64_t prev = self->total_frames_received.fetch_add((int64_t)frameCount, std::memory_order_relaxed);
    if (prev == 0) {
        // The gap between ma_device_start() and the first period is startup
        // latency, not drift. Baseline at the start of that period (not at its
        // arrival) so a healthy stream reads zero instead of one period ahead.
        const double period_ms = pDevice->sampleRate
            ? 1000.0 * double(frameCount) / double(pDevice->sampleRate) : 0.0;
        self->stream_start_ms.store(now_ms() - period_ms, std::memory_order_relaxed);
    }

    (void)pOutput;
}

void MiniAudio::_bind_methods(){
	ClassDB::bind_method(D_METHOD("start_audio"), &MiniAudio::start_audio);
	ClassDB::bind_method(D_METHOD("stop_audio"), &MiniAudio::stop_audio);

	ClassDB::bind_method(D_METHOD("get_sample"), &MiniAudio::get_sample);
	ClassDB::bind_method(D_METHOD("get_sample_int"), &MiniAudio::get_sample_int);
	ClassDB::bind_method(D_METHOD("set_microphone", "index"), &MiniAudio::set_microphone);
	ClassDB::bind_method(D_METHOD("get_microphone"), &MiniAudio::get_microphone);
	ClassDB::bind_method(D_METHOD("init_microphone"), &MiniAudio::init_microphone);
    ClassDB::bind_method(D_METHOD("device_is_ready"), &MiniAudio::device_is_ready);

	ClassDB::bind_method(D_METHOD("get_sample_rate"), &MiniAudio::get_sample_rate);
	ClassDB::bind_method(D_METHOD("get_channels"), &MiniAudio::get_channels);
    ClassDB::bind_method(D_METHOD("get_device_name"), &MiniAudio::get_device_name);
    ClassDB::bind_method(D_METHOD("get_device_names"), &MiniAudio::get_device_names);

    ClassDB::bind_method(D_METHOD("get_magnitude", "a", "b", "mode"), &MiniAudio::get_magnitude);

    ClassDB::bind_method(D_METHOD("get_stream_lag_ms"), &MiniAudio::get_stream_lag_ms);
    ClassDB::bind_method(D_METHOD("get_received_frames"), &MiniAudio::get_received_frames);

}

bool MiniAudio::device_is_ready(){
    return device_ready;
}

int MiniAudio::get_sample_rate(){
    if (!device_ready) return 0;
    return device.sampleRate;
}

int MiniAudio::get_channels(){
    if (!device_ready) return 0;
    return device.capture.channels;
}

MiniAudio::MiniAudio(){
    // Opening the capture device is the caller's job (init_microphone on a
    // worker thread): ma_device_init can block on a broken audio endpoint and
    // must never run on the main thread.
    memset(&device, 0, sizeof(device));
    memset(&context, 0, sizeof(context));
    device_ready = false;
}

MiniAudio::~MiniAudio(){
    if (device_ready) {
        ma_device_uninit(&device);
        device_ready = false;
    }
}

bool MiniAudio::start_audio(){
    if (!device_ready) {
        return false;
    }
    // Clear the counters before the stream can deliver anything: the first
    // period is what sets the real lag baseline.
    stream_running.store(false, std::memory_order_relaxed);
    total_frames_received.store(0, std::memory_order_relaxed);
    stream_start_ms.store(0.0, std::memory_order_relaxed);
    result = ma_device_start(&device);
    if (result != MA_SUCCESS) {
        printf("Failed to start device.\n");
        return false;
    }
    // Fallback baseline for a device that never delivers a period: without one
    // a hung stream would read a healthy zero lag forever.
    if (stream_start_ms.load(std::memory_order_relaxed) == 0.0) {
        stream_start_ms.store(now_ms(), std::memory_order_relaxed);
    }
    stream_running.store(true, std::memory_order_relaxed);
    return true;
}

// Wall clock minus the audio time actually received: the amount by which the
// capture stream is behind real time. Reset whenever the stream is restarted.
double MiniAudio::get_stream_lag_ms() {
    if (!device_ready) {
        return 0.0;
    }
    if (!stream_running.load(std::memory_order_relaxed) || device.sampleRate == 0) {
        return 0.0;
    }
    const double start = stream_start_ms.load(std::memory_order_relaxed);
    if (start == 0.0) {
        return 0.0;
    }
    const double elapsed = now_ms() - start;
    const double captured = double(total_frames_received.load(std::memory_order_relaxed)) * 1000.0 / double(device.sampleRate);
    return elapsed - captured;
}

int64_t MiniAudio::get_received_frames() {
    return total_frames_received.load(std::memory_order_relaxed);
}

float MiniAudio::get_sample() {
    return latest_sample_value.load(std::memory_order_relaxed);
}

int MiniAudio::get_sample_int() {
    return int(get_sample() * 100);
}

Vector2 MiniAudio::get_magnitude(float from_hz, float to_hz, int mode) {
    if (!device_ready) return Vector2(0, 0);
    int channels = device.capture.channels;
    if (channels <= 0 || channels > 8) return Vector2(0, 0);
    if ((int)fft_buffer.size() < fft_size * channels) return Vector2(0, 0);
    if ((int)channel_peaks.size() < channels) return Vector2(0, 0);

    int N = fft_size;
    int sample_rate = device.sampleRate;
    if (sample_rate <= 0) return Vector2(0, 0);

    std::vector<float> channel_sums(channels, 0.0f);
    std::vector<int> channel_counts(channels, 0);
    std::vector<float> channel_max(channels, 0.0f);

    kiss_fft_cfg cfg = kiss_fft_alloc(N, 0, NULL, NULL);
    if (!cfg) return Vector2(0, 0);

    std::vector<kiss_fft_cpx> in(N);
    std::vector<kiss_fft_cpx> out(N);

    for (int ch = 0; ch < channels; ch++) {
        for (int i = 0; i < N; i++) {
            in[i].r = fft_buffer[i * channels + ch];
            in[i].i = 0.0f;
        }

        kiss_fft(cfg, in.data(), out.data());

        for (int k = 0; k < N / 2; k++) {
            float freq = (float)k * sample_rate / N;
            if (freq < from_hz || freq > to_hz) continue;

            float mag = sqrt(out[k].r * out[k].r + out[k].i * out[k].i);

            // Weight by current mic peak
            mag *= channel_peaks[ch];

            if (mode == 0) { 
                channel_sums[ch] += mag;
                channel_counts[ch]++;
            } else { // max
                if (mag > channel_max[ch]) channel_max[ch] = mag;
            }
        }
    }

    Vector2 result;
    if (mode == 0) {
        for (int ch = 0; ch < channels; ch++) {
            if (channel_counts[ch] > 0)
                channel_sums[ch] /= channel_counts[ch];
        }
        result.x = channel_sums[0];
        result.y = channels > 1 ? channel_sums[1] : channel_sums[0];
    } else {
        result.x = channel_max[0];
        result.y = channels > 1 ? channel_max[1] : channel_max[0];
    }

    std::free(cfg);
    return result;
}

void MiniAudio::stop_audio(){
    stream_running.store(false, std::memory_order_relaxed);
    if (device_ready) {
        ma_device_stop(&device);
    }
}

void MiniAudio::init_microphone(){
    if (device_ready) return;

    deviceConfig = ma_device_config_init(ma_device_type_capture);

    deviceConfig.capture.format   = ma_format_f32;
    deviceConfig.capture.channels = 0;
    deviceConfig.sampleRate       = 0;
    deviceConfig.dataCallback     = data_callback;
    deviceConfig.pUserData        = this;

    if (selected_id != -1) {
        deviceConfig.capture.pDeviceID = &selected_device_id;
    }

    result = ma_device_init(NULL, &deviceConfig, &device);
    device_ready = (result == MA_SUCCESS);

    if (!device_ready){
        godot::print_line("Failed");
    } else {
        // Size the shared buffers before the stream can call the data callback:
        // the callback used to resize them while the main thread read them.
        int channels = device.capture.channels;
        if (channels > 0) {
            fft_buffer.assign((size_t)fft_size * (size_t)channels, 0.0f);
            channel_peaks.assign((size_t)channels, 0.0f);
            latest_sample_value.store(0.0f, std::memory_order_relaxed);
            total_frames_received.store(0, std::memory_order_relaxed);
            stream_start_ms.store(0.0, std::memory_order_relaxed);
        }
    }
}

void MiniAudio::set_microphone(int index){
    if (ma_context_init(NULL, 0, NULL, &context) != MA_SUCCESS) {
        return;
    }

    ma_device_info* captureInfos = nullptr;
    ma_uint32 captureCount = 0;

    ma_result ctx_result = ma_context_get_devices(&context, NULL, NULL, &captureInfos, &captureCount);
    // The index came from an earlier enumeration: the device list can shrink in
    // between, and indexing past it is an out-of-bounds read.
    if (ctx_result != MA_SUCCESS || captureInfos == nullptr || index < 0 || (ma_uint32)index >= captureCount) {
        ma_context_uninit(&context);
        return;
    }

    selected_device_id = captureInfos[index].id;
    selected_id = index;

    stream_running.store(false, std::memory_order_relaxed);
    total_frames_received.store(0, std::memory_order_relaxed);

    ma_context_uninit(&context);

    if (device_ready) {
        ma_device_uninit(&device);
        device_ready = false;
    }

    init_microphone();
}

void MiniAudio::clear_buffer(){
    
}

String MiniAudio::get_device_name(){
    if (!device_ready) {
        return "";
    }
    char dev_name[256];
    size_t name_len = 0;

    ma_result err = ma_device_get_name(&device, ma_device_type_capture, dev_name, sizeof(dev_name), &name_len);

    if (err == MA_SUCCESS){
        return string_from_utf8(dev_name);
    }

    return "";
}

PackedStringArray MiniAudio::get_device_names() {
    PackedStringArray names;

    ma_context temp_context;
    ma_result result = ma_context_init(NULL, 0, NULL, &temp_context);
    if (result != MA_SUCCESS) {
        godot::print_line("Failed to init temporary context");
        return names;
    }

    ma_device_info* captureInfos = nullptr;
    ma_uint32 captureCount = 0;

    result = ma_context_get_devices(&temp_context, NULL, NULL, &captureInfos, &captureCount);
    if (result != MA_SUCCESS) {
        godot::print_line("Couldn't get capture devices");
        ma_context_uninit(&temp_context);
        return names;
    }

    for (ma_uint32 i = 0; i < captureCount; i++) {
        names.append(string_from_utf8(captureInfos[i].name));
    }

    ma_context_uninit(&temp_context);
    return names;
}

int MiniAudio::get_microphone(){
	return selected_id;
}
