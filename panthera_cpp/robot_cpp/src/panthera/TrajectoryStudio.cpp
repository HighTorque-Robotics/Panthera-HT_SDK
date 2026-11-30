#include "panthera/TrajectoryStudio.hpp"
#include "panthera/Panthera.hpp"
#include "panthera/third_party/json.hpp"
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
namespace panthera {
using J = nlohmann::json;
using V = std::vector<double>;
namespace fs = std::filesystem;
namespace {
void require(bool c, const char *m) {
    if (!c)
        throw std::invalid_argument(m);
}
double finite(double x) {
    require(std::isfinite(x), "Non-finite value");
    return x;
}
V vector6(const J &j) {
    auto v = j.get<V>();
    require(v.size() == 6, "Expected six joints");
    for (auto x : v)
        finite(x);
    return v;
}
struct Frame {
    double t = 0;
    V p = V(6, 0), v = V(6, 0);
    std::optional<double> gp;
    double gv = 0;
};
J json(const Frame &f) {
    J j = {{"t", f.t}, {"pos", f.p}, {"vel", f.v}};
    if (f.gp) {
        j["gripper_pos"] = *f.gp;
        j["gripper_vel"] = f.gv;
    }
    return j;
}
Frame frame(const J &j) {
    Frame f;
    f.t = finite(j.at("t").get<double>());
    f.p = vector6(j.at("pos"));
    if (j.contains("vel"))
        f.v = vector6(j.at("vel"));
    if (j.contains("gripper_pos")) {
        f.gp = finite(j["gripper_pos"].get<double>());
        f.gv = finite(j.value("gripper_vel", 0.));
    }
    return f;
}
double clock() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
Frame transition(const Frame &a, const Frame &b, double t, double duration) {
    double u = std::clamp(t / duration, 0., 1.), s = 10 * pow(u, 3) - 15 * pow(u, 4) + 6 * pow(u, 5),
           d = (30 * u * u - 60 * pow(u, 3) + 30 * pow(u, 4)) / duration;
    Frame f = a;
    f.t = t;
    for (int i = 0; i < 6; i++) {
        f.p[i] = a.p[i] + s * (b.p[i] - a.p[i]);
        f.v[i] = d * (b.p[i] - a.p[i]);
    }
    if (a.gp && b.gp) {
        f.gp = *a.gp + s * (*b.gp - *a.gp);
        f.gv = d * (*b.gp - *a.gp);
    }
    return f;
}
Frame sample(const std::vector<Frame> &frames, double t) {
    auto it =
        std::upper_bound(frames.begin(), frames.end(), t, [](double t, const Frame &f) { return t < f.t; });
    if (it == frames.begin())
        return *it;
    if (it == frames.end())
        return frames.back();
    auto &b = *it;
    auto &a = *(it - 1);
    double dt = b.t - a.t, u = (t - a.t) / dt;
    Frame f = a;
    f.t = t;
    auto cubic = [&](double p, double q, double v0, double v1) {
        double a3 = 2 * p - 2 * q + dt * (v0 + v1), a2 = -3 * p + 3 * q - dt * (2 * v0 + v1), a1 = dt * v0;
        return std::pair<double, double>{((a3 * u + a2) * u + a1) * u + p,
                                         (3 * a3 * u * u + 2 * a2 * u + a1) / dt};
    };
    for (int i = 0; i < 6; i++) {
        auto pv = cubic(a.p[i], b.p[i], a.v[i], b.v[i]);
        f.p[i] = pv.first;
        f.v[i] = pv.second;
    }
    if (a.gp && b.gp) {
        auto pv = cubic(*a.gp, *b.gp, a.gv, b.gv);
        f.gp = pv.first;
        f.gv = pv.second;
    }
    return f;
}
} // namespace
struct TrajectoryStudio::Impl {
    std::string config;
    fs::path directory;
    bool simulated, execute;
    V velocity = V(6, 1), acceleration = V(6, 1), lower = V(6, -M_PI), upper = V(6, M_PI);
    double gripLow = -1, gripHigh = 1;
    std::mutex mutex;
    std::condition_variable cv;
    bool closing = false;
    std::deque<J> queue;
    std::thread worker;
    J state = {{"mode", "idle"}, {"message", "Ready"}, {"pos", V(6, 0)}, {"completed", 0}, {"progress", 0}};
    Impl(std::string c, std::string d, bool s, bool e)
        : config(std::move(c)), directory(fs::absolute(fs::u8path(d))), simulated(s), execute(e) {
        fs::create_directories(directory);
        auto yaml = YAML::LoadFile(config);
        auto r = yaml["robot"];
        if (r["velocity_limits"])
            velocity = r["velocity_limits"].as<V>();
        if (r["acceleration_limits"])
            acceleration = r["acceleration_limits"].as<V>();
        if (r["joint_limits"]) {
            lower = r["joint_limits"]["lower"].as<V>();
            upper = r["joint_limits"]["upper"].as<V>();
        }
        if (r["gripper_limits"]) {
            gripLow = r["gripper_limits"]["lower"].as<double>();
            gripHigh = r["gripper_limits"]["upper"].as<double>();
        }
        require(velocity.size() == 6 && acceleration.size() == 6 && lower.size() == 6 && upper.size() == 6,
                "Invalid six-joint limits");
        for (int i = 0; i < 6; i++)
            require(velocity[i] > 0 && acceleration[i] > 0, "Invalid speed/acceleration limits");
        worker = std::thread([this] { loop(); });
    }
    ~Impl() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            closing = true;
        }
        cv.notify_all();
        worker.join();
    }
    fs::path file(const std::string &name, const std::string &extension = ".jsonl") {
        auto p = fs::u8path(name);
        require(!name.empty() && p.filename() == p && !p.is_absolute() && p.extension() == extension,
                "Use a plain filename with the expected extension");
        auto result = directory / p;
        require(!fs::is_symlink(result), "Symbolic links are not supported");
        return result;
    }
    void limits(const Frame &f) {
        for (int i = 0; i < 6; i++)
            require(f.p[i] >= lower[i] - 1e-8 && f.p[i] <= upper[i] + 1e-8,
                    "Trajectory exceeds joint limits");
        if (f.gp)
            require(*f.gp >= gripLow && *f.gp <= gripHigh, "Trajectory exceeds gripper limits");
    }
    std::vector<Frame> load(const std::string &name) {
        auto p = file(name);
        require(fs::file_size(p) <= 64 * 1024 * 1024, "Trajectory exceeds 64 MiB");
        std::ifstream input(p);
        require(bool(input), "Cannot open trajectory");
        std::vector<Frame> f;
        std::string line;
        while (std::getline(input, line)) {
            if (line.find_first_not_of(" \r\t") == std::string::npos)
                continue;
            auto x = frame(J::parse(line));
            require(x.t >= 0 && (f.empty() || x.t > f.back().t), "Timestamps must increase");
            require(f.empty() || x.gp.has_value() == f[0].gp.has_value(), "Inconsistent gripper data");
            limits(x);
            f.push_back(x);
            require(f.size() <= 500000, "Too many frames");
        }
        require(!f.empty(), "Empty trajectory");
        double start = f[0].t;
        for (auto &x : f)
            x.t -= start;
        return f;
    }
    double duration(const Frame &a, const Frame &b, double minimum) {
        double d = std::max(1., minimum);
        for (int i = 0; i < 6; i++) {
            double delta = std::abs(a.p[i] - b.p[i]);
            d = std::max({d, 1.1 * 1.875 * delta / velocity[i],
                          1.1 * std::sqrt((10 / std::sqrt(3.)) * delta / acceleration[i])});
        }
        if (a.gp && b.gp) {
            double delta = std::abs(*a.gp - *b.gp);
            d = std::max({d, 3.75 * delta, std::sqrt(12 * delta)});
        }
        return d;
    }
    J modules(J recipe) {
        if (recipe.value("version", 1) == 1) {
            J m = J::array({{{"kind", "start"}, {"duration", 2}}});
            for (size_t i = 0; i < recipe.at("segments").size(); i++) {
                auto &s = recipe["segments"][i];
                m.push_back({{"kind", "trajectory"}, {"file", s.at("file")}});
                if (i + 1 < recipe["segments"].size()) {
                    if (s.value("gap", 0.) != 0)
                        m.push_back({{"kind", "gap"}, {"duration", s.value("gap", 0.)}});
                    m.push_back({{"kind", "transition"}, {"duration", s.value("transition", 2.)}});
                }
            }
            recipe = {{"version", 2}, {"modules", m}};
        }
        require(recipe.value("version", 0) == 2, "Unsupported recipe version");
        auto m = recipe.at("modules");
        require(m.is_array() && m.size() >= 2 && m.size() <= 1000, "Invalid recipe modules");
        require(m[0].value("kind", "") == "start" && m[1].value("kind", "") == "trajectory",
                "Recipe must begin with start, trajectory");
        for (size_t i = 0; i < m.size(); i++) {
            std::string kind = m[i].at("kind");
            if (kind == "trajectory") {
                file(m[i].at("file"));
                require(i > 0 && (m[i - 1]["kind"] == "start" || m[i - 1]["kind"] == "transition"),
                        "Trajectory requires a preceding transition");
            } else {
                require(kind == "start" || kind == "gap" || kind == "transition" || kind == "zero",
                        "Unknown module kind");
                double d = finite(m[i].at("duration").get<double>());
                require(d >= ((kind == "start" || kind == "zero") ? .1 : 0) && d <= 3600,
                        "Invalid module duration");
                if (kind == "start")
                    require(i == 0, "Start must be first");
                else
                    require(i > 1 && (m[i - 1]["kind"] == "trajectory" || m[i - 1]["kind"] == "gap" ||
                                      m[i - 1]["kind"] == "zero"),
                            "Invalid module ordering");
                if (kind == "transition")
                    require(i + 1 < m.size() && m[i + 1]["kind"] == "trajectory",
                            "Transition needs a following trajectory");
            }
        }
        return m;
    }
    std::pair<std::vector<Frame>, J> compile(const J &recipe) {
        auto m = modules(recipe);
        std::vector<Frame> out;
        J stages = J::array();
        for (size_t i = 1; i < m.size(); i++) {
            std::string kind = m[i]["kind"];
            double start = out.empty() ? 0 : out.back().t;
            if (kind == "trajectory") {
                auto source = load(m[i]["file"]);
                require(out.empty() || out[0].gp.has_value() == source[0].gp.has_value(),
                        "Selected trajectories have different gripper data");
                for (size_t k = out.empty() ? 0 : 1; k < source.size(); k++) {
                    auto x = source[k];
                    x.t += start;
                    out.push_back(x);
                }
            } else {
                auto last = out.back();
                last.v = V(6, 0);
                last.gv = 0;
                out.back() = last;
                double d = m[i]["duration"];
                if (kind == "gap") {
                    if (d > 0) {
                        last.t += d;
                        out.push_back(last);
                    }
                } else {
                    Frame target = last;
                    if (kind == "zero")
                        target.p = V(6, 0);
                    else
                        target = load(m[i + 1]["file"])[0];
                    limits(target);
                    d = duration(last, target, d);
                    int steps = std::max(1, int(std::ceil(d / .01)));
                    for (int k = 1; k <= steps; k++) {
                        auto f = transition(last, target, d * k / steps, d);
                        f.t += start;
                        out.push_back(f);
                    }
                }
            }
            stages.push_back({{"start", start},
                              {"end", out.back().t},
                              {"kind", kind},
                              {"label", m[i].value("file", kind)}});
            require(out.size() <= 500000, "Compiled sequence too large");
        }
        return {out, stages};
    }
    // 10 ms resampling + seven-point smoothing, then shape-preserving Hermite velocities.
    std::vector<Frame> prepare(const std::vector<Frame> &input, const J &stages) {
        if (input.size() < 2)
            return input;
        std::vector<double> anchors = {0, input.back().t};
        for (size_t i = 1; i < input.size(); i++)
            if (input[i].t - input[i - 1].t > .03) {
                anchors.push_back(input[i - 1].t);
                anchors.push_back(input[i].t);
            }
        for (auto &s : stages) {
            anchors.push_back(s["start"]);
            anchors.push_back(s["end"]);
        }
        std::vector<double> ts = anchors;
        for (double t = .01; t < input.back().t; t += .01)
            ts.push_back(t);
        std::sort(ts.begin(), ts.end());
        ts.erase(std::unique(ts.begin(), ts.end(), [](double a, double b) { return std::abs(a - b) < 1e-7; }),
                 ts.end());
        require(ts.size() <= 500000, "Playback too long");
        auto linear = input;
        for (size_t i = 0; i + 1 < linear.size(); i++) {
            double dt = linear[i + 1].t - linear[i].t;
            for (int j = 0; j < 6; j++)
                linear[i].v[j] = (linear[i + 1].p[j] - linear[i].p[j]) / dt;
        } // Linear samples explicitly (not original noisy velocities).
        std::vector<Frame> out;
        for (double t : ts) {
            auto it = std::upper_bound(input.begin(), input.end(), t,
                                       [](double t, const Frame &f) { return t < f.t; });
            Frame f;
            if (it == input.begin())
                f = input.front();
            else if (it == input.end())
                f = input.back();
            else {
                auto b = *it, a = *(it - 1);
                double u = (t - a.t) / (b.t - a.t);
                f = a;
                for (int j = 0; j < 6; j++)
                    f.p[j] += u * (b.p[j] - a.p[j]);
                if (a.gp)
                    f.gp = *a.gp + u * (*b.gp - *a.gp);
            }
            f.t = t;
            f.v = V(6, 0);
            f.gv = 0;
            out.push_back(f);
        }
        auto raw = out;
        for (size_t i = 1; i + 1 < out.size(); i++) {
            bool anchored = std::any_of(anchors.begin(), anchors.end(),
                                        [&](double a) { return std::abs(a - out[i].t) < 1e-7; });
            if (anchored)
                continue;
            for (int channel = 0; channel < (out[i].gp ? 7 : 6); channel++) {
                double total = 0;
                int count = 0;
                for (int k = -3; k <= 3; k++) {
                    auto ix = std::clamp<int>(int(i) + k, 0, int(out.size()) - 1);
                    bool crosses = std::any_of(anchors.begin(), anchors.end(), [&](double a) {
                        return a > std::min(out[i].t, out[ix].t) && a < std::max(out[i].t, out[ix].t);
                    });
                    if (crosses)
                        continue;
                    total += channel == 6 ? *raw[ix].gp : raw[ix].p[channel];
                    count++;
                }
                if (channel == 6)
                    out[i].gp = total / count;
                else
                    out[i].p[channel] = total / count;
            }
        }
        for (size_t i = 1; i + 1 < out.size(); i++) {
            if (std::any_of(anchors.begin(), anchors.end(),
                            [&](double a) { return std::abs(a - out[i].t) < 1e-7; }))
                continue;
            double h0 = out[i].t - out[i - 1].t, h1 = out[i + 1].t - out[i].t;
            for (int j = 0; j < (out[i].gp ? 7 : 6); j++) {
                auto p = [&](size_t k) { return j == 6 ? *out[k].gp : out[k].p[j]; };
                double a = (p(i) - p(i - 1)) / h0, b = (p(i + 1) - p(i)) / h1,
                       v = a * b <= 0 ? 0 : 3 * (h0 + h1) / ((2 * h1 + h0) / a + (h1 + 2 * h0) / b);
                if (j == 6)
                    out[i].gv = v;
                else
                    out[i].v[j] = v;
            }
        }
        out.front() = input.front();
        out.back() = input.back();
        out.front().v = out.back().v = V(6, 0);
        out.front().gv = out.back().gv = 0;
        return out;
    }
    J framesJson(const std::vector<Frame> &frames) {
        J r = J::array();
        size_t stride = std::max<size_t>(1, frames.size() / 2000);
        for (size_t i = 0; i < frames.size(); i += stride)
            r.push_back(json(frames[i]));
        if ((frames.size() - 1) % stride)
            r.push_back(json(frames.back()));
        return r;
    }
    J request(const J &j) {
        std::string cmd = j.at("command");
        if (cmd == "state") {
            std::lock_guard<std::mutex> lock(mutex);
            return state;
        }
        if (cmd == "list") {
            J files = J::array(), recipes = J::array();
            for (auto &f : fs::directory_iterator(directory)) {
                if (!f.is_regular_file() || f.is_symlink())
                    continue;
                auto ext = f.path().extension();
                if (ext == ".jsonl")
                    files.push_back(f.path().filename().u8string());
                else if (ext == ".json")
                    recipes.push_back(f.path().filename().u8string());
            }
            return {{"files", files}, {"recipes", recipes}};
        }
        if (cmd == "preview") {
            auto f = load(j.at("file"));
            return {{"frames", framesJson(f)}};
        }
        if (cmd == "compile") {
            auto result = compile(j.at("recipe"));
            return {{"frames", framesJson(prepare(result.first, result.second))}, {"stages", result.second}};
        }
        if (cmd == "save_recipe") {
            modules(j.at("recipe"));
            auto p = file(j.at("file"), ".json");
            require(!fs::exists(p), "Recipe exists; choose a new name");
            std::ofstream o(p);
            o << j.at("recipe").dump(2);
            require(bool(o), "Cannot save recipe");
            return {{"ok", true}};
        }
        if (cmd == "load_recipe") {
            auto p = file(j.at("file"), ".json");
            require(fs::file_size(p) < 1024 * 1024, "Recipe too large");
            std::ifstream in(p);
            J recipe;
            in >> recipe;
            return {{"version", 2}, {"modules", modules(recipe)}};
        }
        if (cmd == "rename" || cmd == "delete") {
            std::string name = j.at("file");
            std::string ext = fs::u8path(name).extension().u8string();
            require(ext == ".jsonl" || ext == ".json", "Invalid extension");
            auto old = file(name, ext);
            if (cmd == "rename") {
                auto target = file(j.at("target"), ext);
                require(!fs::exists(target), "Target already exists");
                fs::rename(old, target);
            } else
                require(fs::remove(old), "File not found");
            return {{"ok", true}};
        }
        require(cmd == "start_gravity" || cmd == "record" || cmd == "stop_record" || cmd == "play" ||
                    cmd == "stop_play" || cmd == "stop",
                "Unknown command");
        if (cmd == "start_gravity" || cmd == "record" || cmd == "play")
            require(simulated || execute, "Restart with --execute to enable hardware commands");
        J command = j;
        if (cmd == "play") {
            std::vector<Frame> f;
            J stages = J::array();
            if (j.contains("recipe")) {
                auto r = compile(j["recipe"]);
                f = r.first;
                stages = r.second;
                command["start_duration"] = modules(j["recipe"])[0]["duration"];
            } else
                f = load(j.at("file"));
            f = prepare(f, stages);
            command["frames"] = J::array();
            for (auto &x : f)
                command["frames"].push_back(json(x));
            int repetitions = j.value("repetitions", 1);
            double interval = finite(j.value("interval", 0.));
            require(repetitions >= 0 && repetitions <= 100000 && interval >= 0 && interval <= 3600,
                    "Invalid repetitions/interval");
        }
        {
            std::lock_guard<std::mutex> lock(mutex);
            require(queue.size() < 10, "Command queue full");
            if (cmd == "stop")
                queue.clear();
            queue.push_back(command);
        }
        cv.notify_all();
        return {{"ok", true}};
    }
    void loop() {
        std::unique_ptr<Panthera> robot;
        Frame actual;
        actual.gp = 0;
        std::string mode = "idle";
        std::vector<Frame> playback, recording;
        std::ofstream recordFile;
        double recordStart = 0, lastRecord = 0, phaseStart = 0, transitionTime = 0, startDuration = 2,
               interval = 0;
        Frame from;
        std::string phase;
        int repetitions = 1, completed = 0;
        auto setState = [&](std::string message) {
            std::lock_guard<std::mutex> lock(mutex);
            state["mode"] = mode;
            state["message"] = message;
            state["completed"] = completed;
        };
        auto stopRecord = [&] {
            if (recordFile.is_open()) {
                recordFile.flush();
                recordFile.close();
            }
        };
        auto begin = [&] {
            from = actual;
            transitionTime = duration(from, playback[0], startDuration);
            phase = "transition";
            phaseStart = clock();
        };
        while (true) {
            J command;
            {
                std::unique_lock<std::mutex> lock(mutex);
                if (closing)
                    break;
                if (!queue.empty()) {
                    command = queue.front();
                    queue.pop_front();
                } else if (mode == "idle") {
                    cv.wait_for(lock, std::chrono::milliseconds(20));
                    continue;
                }
            }
            try {
                if (!command.is_null()) {
                    std::string cmd = command["command"];
                    if (cmd == "stop") {
                        stopRecord();
                        if (robot)
                            robot->set_brake();
                        mode = "idle";
                        setState("Stopped; brake enabled");
                        continue;
                    }
                    if (cmd == "stop_record") {
                        stopRecord();
                        if (mode == "record")
                            mode = "gravity";
                        setState("Recording saved; gravity compensation continues");
                    } else if (cmd == "stop_play") {
                        if (mode == "play")
                            mode = "gravity";
                        setState("Playback stopped; gravity compensation continues");
                    } else {
                        require(mode != "record" && mode != "play",
                                "Stop the current recording/playback first");
                        if (!simulated && !robot)
                            robot = std::make_unique<Panthera>(config);
                        if (robot) {
                            actual.p = robot->getCurrentPos();
                            actual.v = robot->getCurrentVel();
                            actual.gp = robot->getCurrentStateGripper()->position;
                            actual.gv = robot->getCurrentStateGripper()->velocity;
                        }
                        if (cmd == "record") {
                            std::string name =
                                "record_" +
                                std::to_string(std::chrono::system_clock::now().time_since_epoch().count()) +
                                ".jsonl";
                            recordFile.open(file(name));
                            require(bool(recordFile), "Cannot create recording");
                            recordStart = clock();
                            lastRecord = -1;
                            mode = "record";
                            {
                                std::lock_guard<std::mutex> lock(mutex);
                                state["recording_file"] = name;
                            }
                        } else if (cmd == "play") {
                            playback.clear();
                            for (auto &x : command["frames"]) {
                                auto f = frame(x);
                                limits(f);
                                playback.push_back(f);
                            }
                            repetitions = command.value("repetitions", 1);
                            interval = command.value("interval", 0.);
                            startDuration = command.value("start_duration", 2.);
                            completed = 0;
                            mode = "play";
                            begin();
                        } else
                            mode = "gravity";
                        setState("Running " + mode);
                    }
                }
                if (mode == "idle")
                    continue;
                if (robot) {
                    robot->send_get_motor_state_cmd();
                    for (auto s : robot->getCurrentState())
                        require(s->fault == 0, "Motor fault; stopped");
                    require(robot->getCurrentStateGripper()->fault == 0, "Gripper fault; stopped");
                    actual.p = robot->getCurrentPos();
                    actual.v = robot->getCurrentVel();
                    actual.gp = robot->getCurrentStateGripper()->position;
                    actual.gv = robot->getCurrentStateGripper()->velocity;
                }
                Frame target = actual;
                target.v = V(6, 0);
                target.gv = 0;
                bool tracking = mode == "play";
                double now = clock(), progress = 0;
                if (tracking) {
                    double elapsed = now - phaseStart;
                    if (phase == "transition") {
                        target = transition(from, playback[0], elapsed, transitionTime);
                        if (elapsed >= transitionTime) {
                            bool reached = true;
                            for (int i = 0; i < 6; i++)
                                reached &= std::abs(actual.p[i] - playback[0].p[i]) < .05;
                            if (actual.gp && playback[0].gp)
                                reached &= std::abs(*actual.gp - *playback[0].gp) < .05;
                            if (reached) {
                                phase = "body";
                                phaseStart = now;
                            } else
                                require(elapsed < transitionTime + 5,
                                        "Start pose was not reached within 5 seconds");
                        }
                        progress =
                            100 * std::min(elapsed, transitionTime) / (transitionTime + playback.back().t);
                    } else if (phase == "body") {
                        target = sample(playback, elapsed);
                        progress = 100 * (transitionTime + std::min(elapsed, playback.back().t)) /
                                   (transitionTime + playback.back().t);
                        if (elapsed >= playback.back().t) {
                            completed++;
                            if (repetitions > 0 && completed >= repetitions) {
                                mode = "gravity";
                                setState("Playback complete; gravity compensation continues");
                            } else {
                                phase = "gap";
                                phaseStart = now;
                            }
                        }
                    } else {
                        target = playback.back();
                        target.v = V(6, 0);
                        target.gv = 0;
                        progress = 100;
                        if (elapsed >= interval)
                            begin();
                    }
                }
                limits(target);
                if (robot) {
                    auto torque = robot->getGravity(actual.p);
                    double caps[] = {15, 30, 30, 15, 5, 5};
                    for (int i = 0; i < 6; i++)
                        torque[i] = std::clamp(torque[i], -caps[i], caps[i]);
                    require(robot->gripperControlMIT(target.gp.value_or(actual.gp.value_or(0)), target.gv, 0,
                                                     tracking && target.gp ? 5 : 0,
                                                     tracking && target.gp ? .5 : 0, false),
                            "Gripper command rejected");
                    require(robot->posVelTorqueKpKd(target.p, target.v, torque,
                                                    tracking ? V{30, 40, 55, 15, 7, 5} : V(6, 0),
                                                    tracking ? V{3, 4, 5.5, 1.5, .7, .5} : V(6, 0)),
                            "Joint command rejected");
                } else
                    actual = target;
                if (mode == "record" && now - lastRecord >= .01) {
                    actual.t = now - recordStart;
                    recordFile << json(actual).dump() << '\n';
                    require(bool(recordFile), "Recording write failed");
                    lastRecord = now;
                }
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    state["mode"] = mode;
                    state["pos"] = actual.p;
                    state["completed"] = completed;
                    state["progress"] = progress;
                    state["phase"] = phase;
                    if (actual.gp)
                        state["gripper_pos"] = *actual.gp;
                }
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait_for(lock, std::chrono::milliseconds(2), [&] { return closing || !queue.empty(); });
            } catch (const std::exception &e) {
                stopRecord();
                if (robot)
                    try {
                        robot->set_stop();
                    } catch (...) {
                    }
                mode = "idle";
                setState(std::string("ERROR: ") + e.what());
            }
        }
        stopRecord();
        if (robot)
            try {
                robot->set_brake();
            } catch (...) {
            }
    }
};
TrajectoryStudio::TrajectoryStudio(const std::string &config, const std::string &directory, bool simulate,
                                   bool execute)
    : impl(std::make_unique<Impl>(config, directory, simulate, execute)) {}
TrajectoryStudio::~TrajectoryStudio() = default;
std::string TrajectoryStudio::request(const std::string &json) {
    return impl->request(J::parse(json)).dump();
}
} // namespace panthera
