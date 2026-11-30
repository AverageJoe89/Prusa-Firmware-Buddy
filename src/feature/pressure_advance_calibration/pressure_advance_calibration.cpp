/// @file
#include "pressure_advance_calibration.hpp"

#include "calibrated_pressure_advance.hpp"
#include "step_response_analyzer.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <span>
#include <tuple>

#include <Configuration.h>
#include <Marlin/src/Marlin.h>
#include <Marlin/src/feature/pressure_advance/pressure_advance_config.hpp>
#include <Marlin/src/feature/prusa/e-stall_detector.h>
#include <Marlin/src/module/motion.h>
#include <Marlin/src/module/planner.h>
#include <config_store/store_instance.hpp>
#include <filament.hpp>
#include <loadcell.hpp>
#include <logging/log.hpp>
#include <mapi/feedrates/standard_feedrates.hpp>
#include <mapi/motion.hpp>
#include <mapi/parking.hpp>
#include <raii/scope_guard.hpp>
#include <timing.h>
#include <tool/hotend/hotend.hpp>
#include <utils/string_builder.hpp>

#include <option/has_pressure_advance_calibration.h>

static_assert(HAS_PRESSURE_ADVANCE_CALIBRATION());

LOG_COMPONENT_DEF(PressureAdvanceCalibration, logging::Severity::info);

namespace pressure_advance_calibration {

namespace {

    namespace feedrates = buddy::standard_feedrates;

    /// Cross-section of 1.75 mm filament [mm^2]
    constexpr float filament_area_mm2 = 2.4053f;

    /// Flow rates of the test for a 0.4 mm nozzle, scaled with the nozzle diameter.
    /// They span the flows of a typical print, so the result fits the transitions in it.
    constexpr float reference_nozzle_diameter_mm = 0.4f;
    constexpr float low_flow_mm3_s = 1.f;
    constexpr float high_flow_mm3_s = 9.f;
    constexpr float max_high_flow_mm3_s = 14.f;
    constexpr float max_high_flow_hf_nozzle_mm3_s = 20.f;

    /// Durations of the flow rate steps. The load has to settle within each step; the step down to the
    /// low flow settles slower.
    constexpr float high_duration_s = 0.4f;
    constexpr float low_duration_s = 0.6f;

    /// Steady extrusion at the mean flow rate of the test before its first step. It refills the nozzle,
    /// which may have lost melt before the test (oozing, retraction), and lets the melt temperature settle
    /// on the heat the flow takes.
    constexpr float lead_in_duration_s = 2.5f;

    /// The test repeats cycles of a high and a low flow step after the lead-in. The first cycle starts
    /// from the lead-in flow and is not evaluated. The cycles after it run until a series of them that
    /// does not drift anymore determines the result precisely enough.
    constexpr int min_measured_cycles = 5;
    constexpr int max_cycles = 12;

    /// Cycles queued beyond the running one; the next decision comes well before they run out
    constexpr int cycles_queued_ahead = 2;

    /// Relative standard error of the result at which the test stops adding cycles
    constexpr float target_uncertainty = 0.02f;

    /// Relative standard error of the result above which it is rejected
    constexpr float max_uncertainty = 0.05f;

    /// The measured cycles drift when a value changes over them by more than this fraction of its mean
    /// and the change is significant against the scatter [standard errors of the slope]
    constexpr float max_drift = 0.05f;
    constexpr float drift_significance = 2.f;

    /// Step durations are multiplied by this when the response turned out to be too slow
    constexpr float slow_retry_scale = 2.f;

    /// A time constant above this fraction of the step duration means the step did not settle
    constexpr float max_tau_fraction = 0.22f;

    /// Plausible range of the result [s]
    constexpr float min_pressure_advance = 0.004f;
    constexpr float max_pressure_advance = 0.3f;

    /// The load difference between the flow rates has to exceed both [g] and [plateau noise]
    constexpr float min_load_step_g = 30.f;
    constexpr float min_load_step_to_noise = 15.f;

    /// Minimum number of usable steps in each direction
    constexpr size_t min_steps = 3;

    constexpr uint32_t heating_timeout_ms = 5 * 60 * 1000;

    /// The melt viscosity changes by a few percent per degree, and the heater reports the target reached
    /// a few degrees off. The test waits until the temperature holds closer to the target.
    constexpr float stable_temperature_window = 1.f;
    constexpr uint32_t stable_temperature_ms = 5000;

    /// The test runs anyway when the temperature does not hold that close in this time
    constexpr uint32_t stable_temperature_timeout_ms = 30000;

    /// Lets the position lookback refill after the extruder position reset
    constexpr uint32_t position_settle_ms = 50;

    /// The load cell delivers the last samples of the run a little after the motion ends
    constexpr uint32_t sample_latency_ms = 50;

    /// The log file buffer holds only a few lines, the per-segment report is spread out so that it
    /// does not overflow
    constexpr uint32_t log_line_spacing_ms = 50;

    StepResponseAnalyzer analyzer;
    std::atomic<StepResponseAnalyzer *> active_analyzer = nullptr;

    /// The lead-in and all the cycles the test may need; how many of them run depends on the measured values
    struct Plan {
        std::array<StepResponseAnalyzer::Segment, StepResponseAnalyzer::max_segments> segments;
        size_t count = 0;
        float high_duration_s = 0;
        float low_duration_s = 0;

        void add(float velocity_mm_s, float duration_s) {
            segments[count++] = { .length_mm = velocity_mm_s * duration_s, .duration_s = duration_s };
        }

        std::span<const StepResponseAnalyzer::Segment> span() const { return { segments.data(), count }; }
    };

    Plan make_plan(PhysicalToolIndex tool, float duration_scale) {
        const float nozzle_scale = std::clamp(config_store().get_nozzle_diameter(tool) / reference_nozzle_diameter_mm, 0.5f, 2.5f);
        const float max_high_flow = config_store().get_nozzle_is_high_flow(tool) ? max_high_flow_hf_nozzle_mm3_s : max_high_flow_mm3_s;
        const float low_velocity = low_flow_mm3_s * nozzle_scale / filament_area_mm2;
        const float high_velocity = std::min(high_flow_mm3_s * nozzle_scale, max_high_flow) / filament_area_mm2;

        Plan plan;
        plan.high_duration_s = high_duration_s * duration_scale;
        plan.low_duration_s = low_duration_s * duration_scale;
        const float mean_velocity = (high_velocity * plan.high_duration_s + low_velocity * plan.low_duration_s) / (plan.high_duration_s + plan.low_duration_s);
        plan.add(mean_velocity, lead_in_duration_s);
        for (int i = 0; i < max_cycles; ++i) {
            plan.add(high_velocity, plan.high_duration_s);
            plan.add(low_velocity, plan.low_duration_s);
        }
        return plan;
    }

    /// Index of the high flow segment of a cycle, the low flow one follows it.
    /// Also the number of segments of the lead-in and the cycles before it.
    constexpr size_t high_segment(int cycle) {
        return 1 + 2 * static_cast<size_t>(cycle);
    }
    static_assert(high_segment(max_cycles) <= StepResponseAnalyzer::max_segments);

    /// Number of cycles with both segments among the given number of segments
    int finished_cycles(size_t segments) {
        return segments > 0 ? static_cast<int>((segments - 1) / 2) : 0;
    }

    void wait_ms(uint32_t ms) {
        const uint32_t start = ticks_ms();
        while (ticks_diff(ticks_ms(), start) < static_cast<int32_t>(ms)) {
            idle(true);
        }
    }

    float median(std::span<float> values) {
        if (values.empty()) {
            return NAN;
        }
        std::sort(values.begin(), values.end());
        const size_t mid = values.size() / 2;
        return (values.size() % 2) ? values[mid] : 0.5f * (values[mid - 1] + values[mid]);
    }

    /// Determined values, in the order they were added
    struct Values {
        std::array<float, StepResponseAnalyzer::max_segments> values;
        size_t count = 0;

        void add(float value) {
            if (std::isfinite(value)) {
                values[count++] = value;
            }
        }

        std::span<float> span() { return { values.data(), count }; }
    };

    /// Determined values of the cycles
    struct Series {
        std::array<float, max_cycles> cycles;
        std::array<float, max_cycles> values;
        size_t count = 0;

        void add(int cycle, float value) {
            if (std::isfinite(value)) {
                cycles[count] = cycle;
                values[count] = value;
                ++count;
            }
        }

        std::span<const float> span() const { return { values.data(), count }; }
    };

    struct Estimate {
        float value = NAN;
        float standard_error = NAN;
    };

    /// Mean of the values without the lowest and the highest fifth of them, robust against single
    /// outliers. The standard error comes from the winsorized variance (Tukey and McLaughlin).
    Estimate trimmed_mean(std::span<const float> values) {
        const size_t n = values.size();
        if (n < 2) {
            return {};
        }
        std::array<float, max_cycles> sorted;
        std::copy(values.begin(), values.end(), sorted.begin());
        std::sort(sorted.begin(), sorted.begin() + n);
        const size_t trimmed = n / 5;
        const size_t kept = n - 2 * trimmed;
        const float low = sorted[trimmed];
        const float high = sorted[n - 1 - trimmed];

        float kept_sum = 0;
        float winsorized_sum = 0;
        for (size_t i = 0; i < n; ++i) {
            if (i >= trimmed && i < n - trimmed) {
                kept_sum += sorted[i];
            }
            winsorized_sum += std::clamp(sorted[i], low, high);
        }
        const float winsorized_mean = winsorized_sum / n;
        float winsorized_square_sum = 0;
        for (size_t i = 0; i < n; ++i) {
            const float deviation = std::clamp(sorted[i], low, high) - winsorized_mean;
            winsorized_square_sum += deviation * deviation;
        }
        const float winsorized_deviation = std::sqrt(winsorized_square_sum / (n - 1));
        return {
            .value = kept_sum / kept,
            .standard_error = winsorized_deviation * n / (kept * std::sqrt(static_cast<float>(n))),
        };
    }

    /// The values change over the cycles by more than the tolerance and more than their scatter explains
    bool drifts(const Series &series) {
        const size_t n = series.count;
        if (n < 3) {
            return false;
        }
        float mean_cycle = 0;
        float mean_value = 0;
        for (size_t i = 0; i < n; ++i) {
            mean_cycle += series.cycles[i];
            mean_value += series.values[i];
        }
        mean_cycle /= n;
        mean_value /= n;

        float cycle_square_sum = 0;
        float product_sum = 0;
        for (size_t i = 0; i < n; ++i) {
            const float cycle = series.cycles[i] - mean_cycle;
            cycle_square_sum += cycle * cycle;
            product_sum += cycle * (series.values[i] - mean_value);
        }
        const float slope = product_sum / cycle_square_sum;

        float residual_square_sum = 0;
        for (size_t i = 0; i < n; ++i) {
            const float residual = series.values[i] - mean_value - slope * (series.cycles[i] - mean_cycle);
            residual_square_sum += residual * residual;
        }
        const float slope_error = std::sqrt(residual_square_sum / (n - 2) / cycle_square_sum);

        const float change = std::abs(slope) * (series.cycles[n - 1] - series.cycles[0]);
        return change > max_drift * std::abs(mean_value) && std::abs(slope) > drift_significance * slope_error;
    }

    /// Cycles the result is computed from
    struct Window {
        int first_cycle = 0;
        int cycles = 0;
        Estimate tau_rising;
        Estimate tau_falling;
        float pressure_advance = NAN;
        /// Relative standard error of the pressure advance
        float uncertainty = INFINITY;
    };

    /// The longest series of measured cycles up to the last finished one in which nothing drifts.
    /// nullopt when there is no such series of the minimum length yet.
    std::optional<Window> find_window(std::span<const StepResponseAnalyzer::SegmentResult> segments) {
        const int cycles = finished_cycles(segments.size());
        // The first cycle starts from the lead-in flow
        for (int first = 1; first + min_measured_cycles <= cycles; ++first) {
            Series rising, falling, load_steps;
            for (int cycle = first; cycle < cycles; ++cycle) {
                const auto &high = segments[high_segment(cycle)];
                const auto &low = segments[high_segment(cycle) + 1];
                rising.add(cycle, high.tau_s);
                falling.add(cycle, low.tau_s);
                load_steps.add(cycle, high.level - low.level);
            }
            if (drifts(rising) || drifts(falling) || drifts(load_steps)) {
                continue;
            }

            Window window;
            window.first_cycle = first;
            window.cycles = cycles - first;
            if (rising.count >= min_steps && falling.count >= min_steps) {
                window.tau_rising = trimmed_mean(rising.span());
                window.tau_falling = trimmed_mean(falling.span());
                const float up = window.tau_rising.value;
                const float down = window.tau_falling.value;
                window.pressure_advance = combine_time_constants(up, down);
                if (std::isfinite(window.pressure_advance)) {
                    // Propagated through the combination of the two
                    window.uncertainty = std::hypot(down / (up + down) * window.tau_rising.standard_error / up,
                        up / (up + down) * window.tau_falling.standard_error / down);
                }
            }
            return window;
        }
        return std::nullopt;
    }

    /// The window the result is computed from: the one up to the last finished cycle, or one that ends
    /// earlier when the cycles after it drift or scatter. A cycle that ran after the decision to stop
    /// may do that. When no window passes, the latest one there is, for the report.
    std::optional<Window> evaluated_window(std::span<const StepResponseAnalyzer::SegmentResult> segments) {
        std::optional<Window> latest;
        for (int end = finished_cycles(segments.size()); end > min_measured_cycles; --end) {
            const auto window = find_window(segments.first(high_segment(end)));
            if (window && window->uncertainty <= max_uncertainty) {
                return window;
            }
            if (!latest) {
                latest = window;
            }
        }
        return latest;
    }

    bool too_slow(const Window &window, const Plan &plan) {
        return window.tau_rising.value > max_tau_fraction * plan.high_duration_s || window.tau_falling.value > max_tau_fraction * plan.low_duration_s;
    }

    /// What the test extruded
    struct Run {
        /// Number of segments of the plan that ran
        size_t segments = 0;
        /// How many times further cycles were queued after the planner had run out of moves
        uint8_t refills_of_empty_queue = 0;
    };

    /// Runs the test moves and feeds the load cell samples to the analyzer. Adds cycles until the
    /// measured ones determine the result, so that they follow each other without a pause.
    Error measure(const Plan &plan, const Hotend &hotend, const Callbacks &callbacks, Run &run) {
        planner.synchronize();

        // Measure from a fresh origin: the position counter keeps growing and floats would lose resolution
        current_position.e = 0;
        sync_plan_position_e();
        wait_ms(position_settle_ms);

        if (!analyzer.begin(planner.get_axis_position_mm(E_AXIS), plan.span())) {
            return Error::measurement_failed;
        }
        active_analyzer.store(&analyzer, std::memory_order_release);

        run = {};
        bool queued = true;
        float queued_duration_s = 0;
        float queued_length_mm = 0;
        const auto queue_cycles = [&](int cycles) {
            const size_t first_segment = run.segments;
            if (first_segment > 0 && planner.movesplanned() == 0) {
                ++run.refills_of_empty_queue;
            }
            for (; run.segments < std::min(high_segment(cycles), plan.count); ++run.segments) {
                const auto &segment = plan.segments[run.segments];
                queued = queued && mapi::extruder_move(segment.length_mm, segment.length_mm / segment.duration_s);
                queued_duration_s += segment.duration_s;
                queued_length_mm += segment.length_mm;
            }
            if (run.segments > first_segment) {
                // A move queued into an empty planner waits for more moves before it starts, which would
                // stop the flow between two steps
                planner.start_moving();
            }
        };
        // The first cycle is not evaluated
        queue_cycles(1 + min_measured_cycles);

        // Decided after each finished cycle, while the running one and the queued ones extrude
        int checked_cycles = 0;
        bool enough_cycles = false;
        const auto check_cycles = [&] {
            const auto finished = analyzer.results();
            const int cycles = finished_cycles(finished.size());
            if (enough_cycles || cycles == checked_cycles) {
                return;
            }
            checked_cycles = cycles;
            const auto window = find_window(finished);
            if (window && (window->uncertainty <= target_uncertainty || too_slow(*window, plan))) {
                enough_cycles = true;
                log_info(PressureAdvanceCalibration, "enough cycles after %d: measured from cycle %d, uncertainty %.1f %%",
                    cycles, window->first_cycle, static_cast<double>(window->uncertainty * 100.f));
            } else {
                queue_cycles(cycles + 1 + cycles_queued_ahead);
            }
        };

        float plan_duration_s = 0;
        for (const auto &segment : plan.span()) {
            plan_duration_s += segment.duration_s;
        }

        float min_temperature = INFINITY;
        float max_temperature = -INFINITY;

        const uint32_t start_ms = ticks_ms();
        bool timed_out = false;
        uint8_t progress = 0;
        while (planner.busy()) {
            check_cycles();
            if (const float temperature = hotend.nozzle_temp().value_or(NAN); std::isfinite(temperature)) {
                min_temperature = std::min(min_temperature, temperature);
                max_temperature = std::max(max_temperature, temperature);
            }
            const uint32_t elapsed_ms = ticks_ms() - start_ms;
            if (callbacks.on_progress) {
                // The run may end before the plan does, the progress must not go back
                progress = std::max(progress, static_cast<uint8_t>(std::min(99.f, elapsed_ms / (plan_duration_s * 10.f))));
                std::ignore = callbacks.on_progress(Stage::measuring, progress);
            }
            if (elapsed_ms > static_cast<uint32_t>(queued_duration_s * 2000.f) + 5000) {
                timed_out = true;
                planner.quick_stop_and_resume();
                break;
            }
            idle(true);
        }
        planner.synchronize();

        wait_ms(sample_latency_ms);
        active_analyzer.store(nullptr, std::memory_order_release);
        // Make sure no sample is being processed anymore
        loadcell.WaitBarrier();
        analyzer.finish();

        log_info(PressureAdvanceCalibration, "run: %u segments, %.1f s, %.1f mm, nozzle %.1f to %.1f C; samples: gaps %u, unknown positions %u; refills of empty queue %u",
            run.segments, static_cast<double>(queued_duration_s), static_cast<double>(queued_length_mm), static_cast<double>(min_temperature),
            static_cast<double>(max_temperature), analyzer.gaps(), analyzer.unknown_positions(), run.refills_of_empty_queue);

        if (!queued || timed_out || analyzer.results().size() < run.segments) {
            log_error(PressureAdvanceCalibration, "incomplete run (queued %d, timeout %d, segments %u/%u)", queued, timed_out, analyzer.results().size(), run.segments);
            return Error::measurement_failed;
        }
        return Error::none;
    }

    Result evaluate(const Plan &plan, const Run &run) {
        // The analyzer also finalizes the segment after the last one that ran
        const auto segments = analyzer.results().first(run.segments);
        const int cycles = finished_cycles(segments.size());

        for (size_t i = 0; i < segments.size(); ++i) {
            const auto &segment = segments[i];
            ArrayStringBuilder<StepResponseAnalyzer::lags.size() * 7 + 1> lag_taus;
            for (const float tau : segment.lag_tau_s) {
                lag_taus.append_printf(" %.1f", static_cast<double>(tau * 1000.f));
            }
            log_info(PressureAdvanceCalibration, "segment %u %s: tau %.4f s, level %.1f g, noise %.2f g, fit %u, lags [ms]%s",
                i, segment.rising ? "up" : "down", static_cast<double>(segment.tau_s), static_cast<double>(segment.level),
                static_cast<double>(segment.noise), segment.fit_samples, lag_taus.str_nocheck());
            wait_ms(log_line_spacing_ms);
        }

        Values load_steps_rising, load_steps_falling, noises;
        for (int cycle = 1; cycle < cycles; ++cycle) {
            const auto &previous_low = segments[high_segment(cycle) - 1];
            const auto &high = segments[high_segment(cycle)];
            const auto &low = segments[high_segment(cycle) + 1];
            load_steps_rising.add(high.level - previous_low.level);
            load_steps_falling.add(low.level - high.level);
            noises.add(high.noise);
            noises.add(low.noise);
        }

        Result result;

        // The load has to follow the flow: up on the rising steps, down on the falling ones
        // (or the other way around, depending on the load cell orientation)
        const float load_step_rising = median(load_steps_rising.span());
        const float load_step_falling = median(load_steps_falling.span());
        const float noise = median(noises.span());
        result.load_step = 0.5f * std::abs(load_step_rising - load_step_falling);
        const float min_load_step = std::max(min_load_step_g, min_load_step_to_noise * noise);
        log_info(PressureAdvanceCalibration, "load step up %.1f g, down %.1f g, noise %.2f g",
            static_cast<double>(load_step_rising), static_cast<double>(load_step_falling), static_cast<double>(noise));
        wait_ms(log_line_spacing_ms);
        if (!(std::abs(load_step_rising) >= min_load_step && std::abs(load_step_falling) >= min_load_step)
            || std::signbit(load_step_rising) == std::signbit(load_step_falling)) {
            result.error = Error::no_signal;
            return result;
        }

        const auto window = evaluated_window(segments);
        if (!window) {
            log_warning(PressureAdvanceCalibration, "the response kept drifting during %d cycles", cycles);
            result.error = Error::inconsistent;
            return result;
        }
        if (!std::isfinite(window->pressure_advance)) {
            log_warning(PressureAdvanceCalibration, "too few steps with a time constant");
            result.error = Error::inconsistent;
            return result;
        }

        result.tau_rising = window->tau_rising.value;
        result.tau_falling = window->tau_falling.value;
        result.pressure_advance = window->pressure_advance;
        result.uncertainty = window->uncertainty * window->pressure_advance;
        result.cycles = window->cycles;
        log_info(PressureAdvanceCalibration, "cycles %d to %d: tau up %.4f s, down %.4f s, pressure advance %.4f s +- %.4f s",
            window->first_cycle, window->first_cycle + window->cycles - 1, static_cast<double>(result.tau_rising),
            static_cast<double>(result.tau_falling), static_cast<double>(result.pressure_advance), static_cast<double>(result.uncertainty));
        wait_ms(log_line_spacing_ms);

        if (window->uncertainty > max_uncertainty) {
            result.error = Error::inconsistent;
        } else if (too_slow(*window, plan)) {
            result.error = Error::too_slow;
        } else if (!(result.pressure_advance >= min_pressure_advance && result.pressure_advance <= max_pressure_advance)) {
            result.error = Error::out_of_range;
        } else {
            result.pressure_advance = std::round(result.pressure_advance * 1000.f) / 1000.f;
        }
        return result;
    }

    Result calibrate(PhysicalToolIndex tool, const FilamentTypeParameters &filament, const Callbacks &callbacks) {
        // Without the smoothing of pressure advance, the extruder steps are sharp
        pressure_advance::PressureAdvanceDisabler pressure_advance_disabler;
        // The load steps would look like a stall
        BlockEStallDetection block_e_stall_detection;
        // Samples the load cell without interruptions (no channel switching to the filament sensor)
        Loadcell::HighPrecisionEnabler high_precision(loadcell);

        const float original_e = current_position.e;
        ScopeGuard restore_e_position([&] {
            planner.synchronize();
            current_position.e = original_e;
            sync_plan_position_e();
        });

        mapi::fully_deretract(feedrates::extruder(feedrates::Extruder::deretract, filament));

        const Hotend &hotend = Hotend::for_tool(tool);
        Result result;
        for (const float duration_scale : { 1.f, slow_retry_scale }) {
            const Plan plan = make_plan(tool, duration_scale);
            Run run;
            if (const Error error = measure(plan, hotend, callbacks, run); error != Error::none) {
                result.error = error;
                break;
            }
            result = evaluate(plan, run);
            if (result.error != Error::too_slow) {
                break;
            }
            log_info(PressureAdvanceCalibration, "response too slow, retrying with longer steps");
        }

        mapi::retract_to(STANDARD_RETRACT_LENGTH, feedrates::extruder(feedrates::Extruder::retract, filament));
        return result;
    }

} // namespace

void on_loadcell_sample(uint32_t time_us, float load, float e_pos) {
    if (StepResponseAnalyzer *const active = active_analyzer.load(std::memory_order_acquire)) {
        active->add_sample(time_us, load, e_pos);
    }
}

const char *to_string(Error error) {
    switch (error) {
    case Error::none:
        return "none";
    case Error::no_filament:
        return "no filament loaded";
    case Error::flexible_filament:
        return "flexible filaments are not supported";
    case Error::aborted:
        return "aborted";
    case Error::heating_failed:
        return "nozzle did not reach the temperature";
    case Error::measurement_failed:
        return "measurement failed";
    case Error::no_signal:
        return "load does not follow the flow";
    case Error::inconsistent:
        return "inconsistent measurements";
    case Error::too_slow:
        return "pressure settles too slowly";
    case Error::out_of_range:
        return "result out of range";
    }
    return "unknown";
}

std::optional<int16_t> default_nozzle_temperature() {
    if (const auto saved = saved_calibration_temperature()) {
        return saved;
    }
    const auto virtual_tool = VirtualToolIndex::currently_selected_opt();
    if (!virtual_tool) {
        return std::nullopt;
    }
    const FilamentType filament_type = FilamentType::for_tool(*virtual_tool);
    if (filament_type == FilamentType::none) {
        return std::nullopt;
    }
    return filament_type.parameters().nozzle_temperature;
}

Result run(std::optional<int16_t> nozzle_temperature, const Callbacks &callbacks) {
    const auto report = [&](Stage stage, uint8_t percent) {
        return !callbacks.on_progress || callbacks.on_progress(stage, percent);
    };

    const auto tool = PhysicalToolIndex::currently_selected_opt();
    const auto virtual_tool = VirtualToolIndex::currently_selected_opt();
    if (!tool || !virtual_tool) {
        return { .error = Error::no_filament };
    }
    const FilamentType filament_type = FilamentType::for_tool(*virtual_tool);
    if (filament_type == FilamentType::none) {
        return { .error = Error::no_filament };
    }
    const FilamentTypeParameters filament = filament_type.parameters();
    if (filament.is_flexible) {
        return { .error = Error::flexible_filament };
    }

    if (!report(Stage::preparing, 0)) {
        return { .error = Error::aborted };
    }

    // Extrude where the filament load purges
    mapi::home_if_needed_and_park(mapi::get_parking_position(mapi::ParkPosition::purge));
    planner.synchronize();

    Hotend &hotend = Hotend::for_tool(*tool);
    const int16_t max_temperature = hotend.config().max_nozzle_temp - HEATER_MAXTEMP_SAFETY_MARGIN;
    const int16_t requested_temperature = nozzle_temperature.value_or(default_nozzle_temperature().value_or(filament.nozzle_temperature));
    const int16_t temperature = std::clamp<int16_t>(requested_temperature, EXTRUDE_MINTEMP, max_temperature);
    log_info(PressureAdvanceCalibration, "nozzle temperature %d C", temperature);

    const auto original_target = hotend.nozzle_target_temp();
    ScopeGuard restore_temperature([&] {
        hotend.set_nozzle_target_temp(original_target);
    });
    hotend.set_nozzle_target_temp(temperature);

    const uint32_t heating_start_ms = ticks_ms();
    while (!hotend.is_nozzle_temp_reached()) {
        if (!report(Stage::preparing, 0)) {
            return { .error = Error::aborted };
        }
        if (ticks_ms() - heating_start_ms > heating_timeout_ms) {
            return { .error = Error::heating_failed };
        }
        idle(true);
    }

    const uint32_t settling_start_ms = ticks_ms();
    uint32_t stable_since_ms = settling_start_ms;
    float settling_min_temperature = INFINITY;
    float settling_max_temperature = -INFINITY;
    bool settled = true;
    while (ticks_ms() - stable_since_ms < stable_temperature_ms) {
        if (!report(Stage::preparing, 0)) {
            return { .error = Error::aborted };
        }
        const float current_temperature = hotend.nozzle_temp().value_or(NAN);
        settling_min_temperature = std::min(settling_min_temperature, current_temperature);
        settling_max_temperature = std::max(settling_max_temperature, current_temperature);
        if (!(std::abs(current_temperature - temperature) <= stable_temperature_window)) {
            stable_since_ms = ticks_ms();
        }
        if (ticks_ms() - settling_start_ms > stable_temperature_timeout_ms) {
            settled = false;
            break;
        }
        idle(true);
    }
    if (settled) {
        log_info(PressureAdvanceCalibration, "nozzle temperature stable after %u s, %.1f to %.1f C",
            static_cast<unsigned>((ticks_ms() - settling_start_ms) / 1000), static_cast<double>(settling_min_temperature), static_cast<double>(settling_max_temperature));
    } else {
        log_warning(PressureAdvanceCalibration, "nozzle temperature not stable, %.1f to %.1f C; measuring anyway",
            static_cast<double>(settling_min_temperature), static_cast<double>(settling_max_temperature));
    }

    if (!report(Stage::measuring, 0)) {
        return { .error = Error::aborted };
    }

    Result result = calibrate(*tool, filament, callbacks);
    result.nozzle_temperature = temperature;
    if (result.error == Error::none) {
        log_info(PressureAdvanceCalibration, "result: %.3f s", static_cast<double>(result.pressure_advance));
    } else {
        log_warning(PressureAdvanceCalibration, "failed: %s", to_string(result.error));
    }
    return result;
}

} // namespace pressure_advance_calibration
