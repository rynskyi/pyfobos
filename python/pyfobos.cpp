// nanobind binding: the whole public API of pyfobos.

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cmath>
#include <complex>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

extern "C" {
#include "pf_convert.h"
#include "pf_device.h"
#include "pf_firmware.h"
#include "pf_header.h"
#include "pf_limits.h"
#include "pf_protocol.h"
}

namespace nb = nanobind;
using namespace nb::literals;

// ---- Errors: one class per caller reaction -----------------------------------

struct Error : std::runtime_error {
    using std::runtime_error::runtime_error;
};
struct NotFoundError : Error {  // nothing to talk to: fix the setup
    using Error::Error;
};
struct UnsupportedError : Error {  // outside what this hardware can do: fix the request
    using Error::Error;
};
struct DeviceError : Error {  // the device stopped cooperating: retry or restart it
    using Error::Error;
};
struct ControlTimeoutError : DeviceError {  // the request never reached the device
    using DeviceError::DeviceError;
};

[[noreturn]] static void raise(int rc, const std::string& what) {
    const std::string text = what + ": " + pf_error_text(rc);
    switch (rc) {
        case PF_ERR_NOT_FOUND:
        case PF_ERR_ACCESS:
        case PF_ERR_FIRMWARE:
            throw NotFoundError(text);
        case PF_ERR_UNSUPPORTED:
            throw UnsupportedError(text);
        case PF_ERR_TIMEOUT:
            throw ControlTimeoutError(text);
        case PF_ERR_STATE:
            throw std::runtime_error(text);
        case PF_ERR_PARAM:
            throw std::invalid_argument(text);
        default:
            throw DeviceError(text);
    }
}

static void check(int rc, const char* what) {
    if (rc != PF_OK) raise(rc, what);
}

// ---- Limits ------------------------------------------------------------------

static const PfLimits& limits_for(int hw_major) {
    const PfLimits* limits = pf_limits_for(hw_major);
    if (!limits)
        throw UnsupportedError("unknown Fobos hardware revision " + std::to_string(hw_major) + ".x");
    return *limits;
}

static const PfFirmware& firmware_for(int hw_major, const std::string& fw_version) {
    const PfFirmware* firmware = pf_firmware_for(hw_major, fw_version.c_str());
    if (!firmware)
        throw UnsupportedError("Fobos firmware " + fw_version + " is not known to this library");
    return *firmware;
}

static std::string mhz(double hz) {
    char text[32];
    std::snprintf(text, sizeof(text), "%g", hz / 1e6);
    return text;
}

static void check_sample_rate(const PfLimits& l, double rate) {
    if (pf_limits_sample_rate_ok(&l, rate)) return;
    std::string msg = "Fobos rev " + std::to_string(l.hw_major) + " cannot sample at " + mhz(rate) +
                      " Msps; ";
    if (l.sample_rate_count == 0) {
        msg += "range is " + mhz(l.min_sample_rate) + ".." + mhz(l.max_sample_rate) + " Msps";
    } else {
        msg += "available:";
        for (int i = 0; i < l.sample_rate_count; i++) msg += " " + mhz(l.sample_rates[i]);
    }
    throw UnsupportedError(msg);
}

static void check_frequency(const PfLimits& l, double freq) {
    if (pf_limits_frequency_ok(&l, freq)) return;
    throw UnsupportedError("Fobos rev " + std::to_string(l.hw_major) + " cannot tune to " +
                           mhz(freq) + " MHz; range is " + mhz(l.min_freq) + ".." +
                           mhz(l.max_freq) + " MHz");
}

// ---- Device ------------------------------------------------------------------

struct Info {
    std::string hw_revision, fw_version, fw_build, manufacturer, product, serial;
    int hw_major = 0;
};

struct Stats {
    int64_t blocks = 0, dropped_blocks = 0, bad_transfers = 0, broken_blocks = 0,
            counter_faults = 0;
};

// One block of the stream, as read() returns it.
struct Block {
    nb::object samples;
    int64_t index = 0;
    int64_t time_ns = 0;
    std::optional<int64_t> tune;
    std::optional<bool> retuning;
};

// Switch position for each entry of PfLimits::lna_gains (positions 0 and 1 are both 0 dB).
static const int LNA_CODES[] = {0, 2, 3};

static const double DEFAULT_QUEUE_SECONDS = 0.05;

struct Device {
    PfDevice* dev = nullptr;
    Info info;
    const PfLimits* limits = nullptr;
    const PfFirmware* firmware = nullptr;
    double sample_rate = 0;
    int block_samples = 0;

    explicit Device(const std::optional<std::string>& serial) {
        int rc;
        {
            nb::gil_scoped_release release;
            rc = pf_open(&dev, serial ? serial->c_str() : nullptr);
        }
        if (rc != PF_OK) raise(rc, serial ? "open Fobos SDR " + *serial : "open Fobos SDR");

        const PfInfo* i = pf_info(dev);
        info = {i->hw_revision, i->fw_version, i->fw_build, i->manufacturer, i->product, i->serial};
        info.hw_major = std::atoi(i->hw_revision);
        firmware = pf_firmware(dev);
        limits = pf_limits_for(info.hw_major);
        if (!limits) {
            close();
            throw UnsupportedError("unknown Fobos hardware revision " + info.hw_revision);
        }
    }

    ~Device() { close(); }

    PfDevice* handle() const {
        if (!dev) throw std::runtime_error("device is closed");
        return dev;
    }

    template <typename F>
    void control(const char* what, F&& request) {
        PfDevice* d = handle();
        int rc;
        {
            nb::gil_scoped_release release;
            rc = request(d);
        }
        check(rc, what);
    }

    void set_sample_rate(double rate) {
        check_sample_rate(*limits, rate);
        control("set sample rate", [=](PfDevice* d) { return pf_set_sample_rate(d, rate); });
        sample_rate = rate;
    }

    void set_frequency(double freq) {
        check_frequency(*limits, freq);
        control("set frequency", [=](PfDevice* d) { return pf_set_frequency(d, freq); });
    }

    void set_bandwidth(double bandwidth) {
        control("set bandwidth", [=](PfDevice* d) { return pf_set_bandwidth(d, bandwidth); });
    }

    void set_auto_bandwidth(double ratio) {
        control("set auto bandwidth",
                [=](PfDevice* d) { return pf_set_auto_bandwidth(d, ratio); });
    }

    int set_lna_gain(double gain_db) {
        const int index = pf_limits_lna_index(limits, gain_db);
        const int code = LNA_CODES[index];
        control("set LNA gain", [=](PfDevice* d) { return pf_set_lna(d, code); });
        return limits->lna_gains[index];
    }

    int set_vga_gain(double gain_db) {
        const int gain = pf_limits_vga_gain(limits, gain_db);
        const int code = (gain - limits->vga_gain_min) / limits->vga_gain_step;
        control("set VGA gain", [=](PfDevice* d) { return pf_set_vga(d, code); });
        return gain;
    }

    void start(int block, int num_transfers, int queue_blocks, bool dc_filter, bool iq_balance) {
        const int unit = block_unit();
        if (block <= 0 || block % unit != 0)
            throw std::invalid_argument("block_samples must be a multiple of " +
                                        std::to_string(unit) + " with firmware " +
                                        info.fw_version);
        if (sample_rate <= 0) throw std::runtime_error("set the sample rate before starting");
        if (queue_blocks <= 0) {
            queue_blocks = (int)std::ceil(DEFAULT_QUEUE_SECONDS * sample_rate / block);
            if (queue_blocks < 16) queue_blocks = 16;
        }
        PfStreamConfig config = {block, num_transfers, queue_blocks, dc_filter, iq_balance};
        control("start stream", [&](PfDevice* d) { return pf_stream_start(d, &config); });
        block_samples = block;
    }

    void stop() {
        if (!dev || !pf_stream_active(dev)) return;
        control("stop stream", [](PfDevice* d) { return pf_stream_stop(d); });
    }

    bool streaming() const { return dev && pf_stream_active(dev); }

    int block_unit() const { return PF_PACKS_PER_UNIT * firmware->pack_samples; }

    Block read(double timeout) {
        PfDevice* d = handle();
        if (!pf_stream_active(d)) throw std::runtime_error("stream is not started");

        const size_t n = (size_t)block_samples;
        auto* samples = new std::complex<float>[n];
        PfBlockInfo block{};
        int rc;
        {
            nb::gil_scoped_release release;
            rc = pf_stream_read(d, reinterpret_cast<float*>(samples), &block,
                                (int)std::lround(timeout * 1000.0));
        }
        if (rc != PF_OK) {
            delete[] samples;
            if (rc == PF_ERR_TIMEOUT) throw DeviceError("no samples within the timeout");
            raise(rc, "read");
        }
        nb::capsule owner(samples, [](void* p) noexcept {
            delete[] static_cast<std::complex<float>*>(p);
        });
        nb::ndarray<nb::numpy, std::complex<float>, nb::ndim<1>> array(samples, {n}, owner);
        Block result{nb::cast(array), block.index, block.time_ns, std::nullopt, std::nullopt};
        if (firmware->sample_counter) {
            result.tune = block.tune;
            result.retuning = block.retuning != 0;
        }
        return result;
    }

    int64_t next_index() const { return dev ? pf_stream_next_index(dev) : 0; }

    Stats stats() {
        PfStreamStats s{};
        pf_stream_stats(handle(), &s);
        return {s.blocks, s.dropped_blocks, s.bad_transfers, s.broken_blocks, s.counter_faults};
    }

    void close() {
        if (!dev) return;
        PfDevice* d = dev;
        dev = nullptr;
        nb::gil_scoped_release release;
        pf_close(d);
    }

    void reset() {
        if (!dev) return;
        PfDevice* d = dev;
        dev = nullptr;
        nb::gil_scoped_release release;
        pf_reset(d);
    }
};

static std::vector<std::string> list_devices() {
    char serials[PF_MAX_DEVICES][PF_STRING_LEN];
    int count;
    {
        nb::gil_scoped_release release;
        count = pf_list(serials, PF_MAX_DEVICES, nullptr);
    }
    if (count < 0) raise(count, "list devices");
    return std::vector<std::string>(serials, serials + count);
}

// The stream converter on its own, for tests: needs no device.
struct Converter {
    PfConverter state;

    Converter(int pack_samples, bool dc_filter, bool iq_balance, float balance_alpha) {
        if (pack_samples <= 0 || pack_samples % 256 != 0)
            throw std::invalid_argument("pack_samples must be a multiple of 256");
        pf_converter_init(&state, pack_samples, dc_filter, iq_balance, balance_alpha);
    }

    nb::tuple convert(nb::ndarray<uint16_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> raw,
                      const std::optional<std::vector<int>>& order) {
        const size_t n = raw.shape(0) / 2;
        const size_t unit = (size_t)PF_PACKS_PER_UNIT * state.pack_samples;
        if (n == 0 || n % unit != 0 || raw.shape(0) % 2 != 0)
            throw std::invalid_argument("raw must hold a multiple of " + std::to_string(2 * unit) +
                                        " words");
        if (order) {
            if (order->size() != n / state.pack_samples)
                throw std::invalid_argument("order must name every pack");
            for (int p : *order)
                if (p < 0 || (size_t)p >= order->size())
                    throw std::invalid_argument("order holds a position outside the transfer");
        }
        auto* samples = new std::complex<float>[n];
        const unsigned flags = pf_convert(&state, raw.data(), n, order ? order->data() : nullptr,
                                          reinterpret_cast<float*>(samples));
        nb::capsule owner(samples, [](void* p) noexcept {
            delete[] static_cast<std::complex<float>*>(p);
        });
        nb::ndarray<nb::numpy, std::complex<float>, nb::ndim<1>> array(samples, {n}, owner);
        return nb::make_tuple(array, flags);
    }
};

// The counter headers of one transfer, for tests: needs no device. Returns None
// if a header is invalid, else (first_slot, end_slot, contiguous, order,
// first_tune, last_tune, retuning, faults).
static nb::object read_headers(nb::ndarray<uint16_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> raw,
                               int pack_samples) {
    if (pack_samples <= 0 || raw.shape(0) == 0 || raw.shape(0) % ((size_t)2 * pack_samples) != 0)
        throw std::invalid_argument("raw must hold whole packs");
    const int packs = (int)(raw.shape(0) / ((size_t)2 * pack_samples));
    std::vector<int> order(packs, -1);
    PfTransferHeader h{};
    if (!pf_header_transfer(raw.data(), packs, pack_samples, order.data(), &h)) return nb::none();
    nb::list positions;
    if (h.contiguous)
        for (int p : order) positions.append(p);
    return nb::make_tuple(h.first_slot, h.end_slot, h.contiguous != 0, nb::tuple(positions),
                          h.first_tune, h.last_tune, h.retuning != 0, h.faults);
}

NB_MODULE(pyfobos, m) {
    m.doc() = "RigExpert Fobos SDR receivers (agile firmware) with a gap-aware sample clock.";
    m.attr("__version__") = PYFOBOS_VERSION;

    auto error = nb::exception<Error>(m, "Error");
    nb::exception<NotFoundError>(m, "NotFoundError", error.ptr());
    nb::exception<UnsupportedError>(m, "UnsupportedError", error.ptr());
    auto device_error = nb::exception<DeviceError>(m, "DeviceError", error.ptr());
    nb::exception<ControlTimeoutError>(m, "ControlTimeoutError", device_error.ptr());

    nb::class_<PfLimits>(m, "Limits", "What one hardware generation can do.")
        .def_ro("hw_major", &PfLimits::hw_major)
        .def_ro("min_freq", &PfLimits::min_freq, "Hz")
        .def_ro("max_freq", &PfLimits::max_freq, "Hz")
        .def_ro("min_sample_rate", &PfLimits::min_sample_rate, "Hz")
        .def_ro("max_sample_rate", &PfLimits::max_sample_rate, "Hz")
        .def_prop_ro(
            "sample_rates",
            [](const PfLimits& l) {
                nb::list rates;
                for (int i = 0; i < l.sample_rate_count; i++) rates.append(l.sample_rates[i]);
                return nb::tuple(rates);
            },
            "Exact rates the hardware offers; empty = any rate within the range.")
        .def_prop_ro(
            "lna_gains",
            [](const PfLimits& l) {
                nb::list gains;
                for (int i = 0; i < l.lna_gain_count; i++) gains.append(l.lna_gains[i]);
                return nb::tuple(gains);
            },
            "LNA gain steps, nominal dB.")
        .def_ro("vga_gain_min", &PfLimits::vga_gain_min, "Nominal dB.")
        .def_ro("vga_gain_max", &PfLimits::vga_gain_max, "Nominal dB.")
        .def_ro("vga_gain_step", &PfLimits::vga_gain_step, "dB.")
        .def("check_sample_rate", &check_sample_rate, "rate"_a,
             "Raise UnsupportedError if the hardware cannot sample at this rate.")
        .def("check_frequency", &check_frequency, "freq"_a,
             "Raise UnsupportedError if the hardware cannot tune here.");

    nb::class_<PfFirmware>(m, "Firmware", "What the firmware a device runs can do.")
        .def_ro("extension", &PfFirmware::extension,
                "0 = the vendor's firmware; N = extension xN built on top of it.")
        .def_ro("pack_samples", &PfFirmware::pack_samples,
                "Complex samples in one pack, the unit the firmware sends.")
        .def_prop_ro("sample_counter", [](const PfFirmware& f) { return f.sample_counter != 0; },
                     "The device counts samples itself: Block.index is exact, and Block.tune\n"
                     "and Block.retuning are available.")
        .def_prop_ro(
            "max_live_control_rate",
            [](const PfFirmware& f) -> std::optional<double> {
                if (f.max_live_control_rate <= 0) return std::nullopt;
                return f.max_live_control_rate;
            },
            "Above this rate control requests time out while streaming; None = no limit.")
        .def_ro("tune_settle", &PfFirmware::tune_settle,
                "Seconds the library leaves after a frequency change before its next\n"
                "request, because this firmware may otherwise report that request done\n"
                "before it has run; 0 = not needed.")
        .def("__repr__", [](const PfFirmware& f) {
            return "Firmware(extension=" + std::to_string(f.extension) +
                   ", pack_samples=" + std::to_string(f.pack_samples) +
                   ", sample_counter=" + (f.sample_counter ? "True" : "False") +
                   ", max_live_control_rate=" +
                   (f.max_live_control_rate > 0 ? mhz(f.max_live_control_rate) + "e6" : "None") + ")";
        });

    m.def("firmware_for", &firmware_for, "hw_major"_a, "fw_version"_a, nb::rv_policy::reference,
          "What a firmware version can do. Needs no device.");
    m.def("limits_for", &limits_for, "hw_major"_a, nb::rv_policy::reference,
          "Limits of a hardware generation (3 or 4). Needs no device.");
    m.def("list_devices", &list_devices, "Serials of connected devices running the agile firmware.");

    nb::class_<Info>(m, "Info")
        .def_ro("hw_revision", &Info::hw_revision)
        .def_ro("hw_major", &Info::hw_major)
        .def_ro("fw_version", &Info::fw_version)
        .def_ro("fw_build", &Info::fw_build)
        .def_ro("manufacturer", &Info::manufacturer)
        .def_ro("product", &Info::product)
        .def_ro("serial", &Info::serial)
        .def("__repr__", [](const Info& i) {
            return "Info(serial='" + i.serial + "', hw_revision='" + i.hw_revision +
                   "', fw_version='" + i.fw_version + "')";
        });

    nb::class_<Stats>(m, "Stats", "Counters of the current (or last) stream run.")
        .def_ro("blocks", &Stats::blocks, "Blocks the device sent.")
        .def_ro("dropped_blocks", &Stats::dropped_blocks,
                "Blocks discarded because the reader was behind.")
        .def_ro("bad_transfers", &Stats::bad_transfers,
                "Short or failed USB transfers; their samples are lost.")
        .def_ro("broken_blocks", &Stats::broken_blocks,
                "Blocks discarded for a gap or an unreadable header inside them\n"
                "(firmware with a sample counter only).")
        .def_ro("counter_faults", &Stats::counter_faults,
                "Faults the firmware reported in its own sample counter; 0 in a healthy stream.")
        .def("__repr__", [](const Stats& s) {
            return "Stats(blocks=" + std::to_string(s.blocks) +
                   ", dropped_blocks=" + std::to_string(s.dropped_blocks) +
                   ", bad_transfers=" + std::to_string(s.bad_transfers) +
                   ", broken_blocks=" + std::to_string(s.broken_blocks) +
                   ", counter_faults=" + std::to_string(s.counter_faults) + ")";
        });

    nb::class_<Block>(m, "Block",
                      "A contiguous run of samples. Samples that never reached the caller show\n"
                      "as a jump in index from one block to the next.")
        .def_ro("samples", &Block::samples, "complex64 array, full scale = 1.")
        .def_ro("index", &Block::index,
                "Position of the first sample since stream start. Exact when\n"
                "Device.firmware.sample_counter is set; otherwise counted from USB transfers,\n"
                "which misses samples the device itself failed to send.")
        .def_ro("time_ns", &Block::time_ns, "time.monotonic_ns() when the block arrived.")
        .def_ro("tune", &Block::tune,
                "Retunes completed before the first sample, since stream start. The first\n"
                "block with a new value and retuning False is entirely on the new frequency.\n"
                "None without a sample counter.")
        .def_ro("retuning", &Block::retuning,
                "A retune was under way somewhere in the block. None without a sample counter.")
        .def("__repr__", [](const Block& b) {
            return "Block(index=" + std::to_string(b.index) +
                   ", time_ns=" + std::to_string(b.time_ns) +
                   ", tune=" + (b.tune ? std::to_string(*b.tune) : "None") +
                   ", retuning=" + (b.retuning ? (*b.retuning ? "True" : "False") : "None") + ")";
        });

    nb::class_<Converter>(m, "_Converter", "Raw transfer words -> samples. For tests.")
        .def(nb::init<int, bool, bool, float>(), "pack_samples"_a = 4096, "dc_filter"_a = true,
             "iq_balance"_a = true, "balance_alpha"_a = 0.1f)
        .def("convert", &Converter::convert, "raw"_a, "order"_a = nb::none(),
             "Returns (samples, flags). order[i] = arrival position of the pack that\n"
             "belongs at position i; None takes the order from the transfer's flag.");
    m.def("_read_headers", &read_headers, "raw"_a, "pack_samples"_a = 8192,
          "Counter headers of one raw transfer. For tests.");

    nb::class_<Device>(m, "Device")
        .def(nb::init<const std::optional<std::string>&>(), "serial"_a = nb::none(),
             "Open a device by serial, or the first one found.")
        .def_ro("info", &Device::info)
        .def_prop_ro("limits", [](const Device& d) { return d.limits; },
                     nb::rv_policy::reference)
        .def_prop_ro("firmware", [](const Device& d) { return d.firmware; },
                     nb::rv_policy::reference)
        .def_prop_ro("block_unit", &Device::block_unit,
                     "Block sizes are multiples of this many samples (it depends on the firmware).")
        .def_ro("sample_rate", &Device::sample_rate, "Hz; 0 until set.")
        .def("set_sample_rate", &Device::set_sample_rate, "rate"_a, "Not while streaming.")
        .def("set_frequency", &Device::set_frequency, "freq"_a)
        .def("set_bandwidth", &Device::set_bandwidth, "bandwidth"_a,
             "Exact baseband filter bandwidth; the hardware picks its nearest step.")
        .def("set_auto_bandwidth", &Device::set_auto_bandwidth, "ratio"_a,
             "Filter bandwidth as a fraction of the sample rate (the default is 0.9).")
        .def("set_lna_gain", &Device::set_lna_gain, "gain_db"_a,
             "Nearest of limits.lna_gains; returns the step applied, dB.")
        .def("set_vga_gain", &Device::set_vga_gain, "gain_db"_a,
             "Nearest step within limits.vga_gain_min..max; returns the gain applied, dB.")
        .def("start", &Device::start, "block_samples"_a = 16384, "num_transfers"_a = 16,
             "queue_blocks"_a = 0, "dc_filter"_a = true, "iq_balance"_a = true,
             "Start RX with blocks of block_samples, a multiple of block_unit.\n"
             "queue_blocks = 0 sizes the queue for 50 ms of samples.")
        .def("stop", &Device::stop)
        .def_prop_ro("streaming", &Device::streaming)
        .def("read", &Device::read, "timeout"_a = 1.0,
             "Next Block of the stream.")
        .def_prop_ro("next_index", &Device::next_index,
                     "Index right after the last block received: where the next block starts\n"
                     "if nothing is lost in between.")
        .def_prop_ro("stats", &Device::stats)
        .def("close", &Device::close)
        .def("reset", &Device::reset, "Reboot the device; this object is closed afterwards.")
        .def("__enter__", [](nb::object self) { return self; })
        .def("__exit__", [](Device& d, nb::handle, nb::handle, nb::handle) { d.close(); },
             "exc_type"_a.none(), "exc"_a.none(), "tb"_a.none());
}
