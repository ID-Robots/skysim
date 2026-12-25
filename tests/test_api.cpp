// ControlServer: REST surface against a fake tick thread (queue consumer fulfilling
// promises) and canned snapshots. Uses the real HTTP stack via httplib::Client.
#include <httplib.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <utility>

#include "api/control_server.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                                          \
    do {                                                                                                     \
        if (!(cond)) {                                                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                      \
            ++g_failures;                                                                                    \
        }                                                                                                    \
    } while (0)

constexpr int kPort = 18642;
constexpr int kCameraPort = 18643;

} // namespace

int main() {
    using namespace skysim::api;

    // --- CommandQueue basics. ---
    {
        CommandQueue q;
        DespawnCommand d;
        d.id = 7;
        q.push(Command{std::move(d)});
        auto drained = q.drain();
        CHECK(drained.size() == 1);
        CHECK(q.drain().empty());
        std::get<DespawnCommand>(drained[0]).done.set_value(false); // don't leak the promise
    }

    CommandQueue queue;
    std::atomic<bool> stop{false};
    std::atomic<bool> saw_launch_process{false};
    std::atomic<int> last_instance{-2};
    std::atomic<double> last_capacity_mah{-1.0};
    std::atomic<double> last_full_v{-1.0};
    std::atomic<double> last_empty_v{-1.0};
    std::atomic<double> last_hover_a{-1.0};
    std::atomic<size_t> path_checks{0};
    std::atomic<size_t> battery_resets{0};
    std::atomic<uint32_t> last_battery_id{0};
    std::atomic<size_t> last_waypoint_count{0};
    std::atomic<double> last_clearance{-1.0};
    std::atomic<double> last_sim_speedup{0.0};
    std::atomic<size_t> spawns{0};
    std::atomic<bool> last_quadplane{false};

    // Fake tick thread: drain + answer. Spawn -> fixed result; despawn and battery reset
    // -> ok iff id == 1.
    // Path checks return a hit, a clear result, or unavailable geometry based on the first
    // waypoint's north coordinate so the HTTP response cases stay deterministic.
    std::thread consumer([&] {
        while (!stop.load()) {
            for (auto &cmd : queue.drain()) {
                if (auto *s = std::get_if<SpawnCommand>(&cmd)) {
                    saw_launch_process = s->request.launch_process;
                    last_instance = s->request.instance;
                    last_capacity_mah = s->request.battery.capacity_mah;
                    last_full_v = s->request.battery.full_v;
                    last_empty_v = s->request.battery.empty_v;
                    last_hover_a = s->request.battery.hover_a;
                    last_sim_speedup = s->request.sim_speedup;
                    last_quadplane = s->request.frame == skysim::vehicle::kFrameQuadPlane;
                    ++spawns;
                    s->done.set_value(skysim::vehicle::SpawnResult{1, 30, 9302, 6060});
                } else if (auto *d = std::get_if<DespawnCommand>(&cmd)) {
                    d->done.set_value(d->id == 1);
                } else if (auto *b = std::get_if<BatteryResetCommand>(&cmd)) {
                    ++battery_resets;
                    last_battery_id = b->id;
                    b->done.set_value(b->id == 1);
                } else if (auto *p = std::get_if<PathCheckCommand>(&cmd)) {
                    ++path_checks;
                    last_waypoint_count = p->waypoints_ned.size();
                    last_clearance = p->clearance_m;

                    PathCheckResult result;
                    if (!p->waypoints_ned.empty() && p->waypoints_ned.front()[0] == 1.0) {
                        result.geometry_available = true;
                        result.hits.push_back({1, {12.0, -3.5, -20.0}, 7.25});
                    } else if (!p->waypoints_ned.empty() && p->waypoints_ned.front()[0] == 9.0) {
                        result.geometry_available = true;
                    }
                    p->done.set_value(std::move(result));
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    ControlServer::Snapshots snaps;
    snaps.vehicles = [] {
        VehicleInfo v;
        v.id = 1;
        v.instance = 30;
        v.json_port = 9302;
        v.mavlink_tcp_port = 6060;
        v.connected = true;
        v.frozen = true;
        v.silent_ticks = 4;
        v.pos_ned[0] = 1.5;
        v.sim_speedup = 5.0;
        return std::vector<VehicleInfo>{v};
    };
    snaps.metrics = [] {
        MetricsInfo m;
        m.tick = 1234;
        m.sim_time_s = 1.5425;
        m.tick_p99_us = 321.5;
        m.vehicles = 1;
        m.freezes = 1;
        m.world_speedup = 2.0;
        return m;
    };

    {
        ControlServer server("127.0.0.1", kPort, queue, snaps);
        httplib::Client client("127.0.0.1", kPort);
        client.set_read_timeout(15, 0);

        auto spawn = client.Post("/vehicles", "{\"launch_process\":true}", "application/json");
        CHECK(spawn && spawn->status == 200);
        CHECK(spawn && spawn->body.find("\"id\":1") != std::string::npos);
        CHECK(spawn && spawn->body.find("\"json_port\":9302") != std::string::npos);
        CHECK(saw_launch_process.load());

        auto spawn2 = client.Post("/vehicles", "{}", "application/json");
        CHECK(spawn2 && spawn2->status == 200);
        CHECK(!saw_launch_process.load()); // absent key parses as false
        CHECK(last_instance.load() == -1); // absent instance -> skysim allocates

        auto spawn3 = client.Post("/vehicles", "{\"instance\":7}", "application/json");
        CHECK(spawn3 && spawn3->status == 200);
        CHECK(last_instance.load() == 7); // gateway-chosen instance passes through

        // A spawn that says nothing about its pack gets the compiled-in 3S hobby default,
        // which is what every caller written before the pack was configurable sends.
        CHECK(std::fabs(last_capacity_mah.load() - 3300.0) < 1e-6);
        CHECK(std::fabs(last_full_v.load() - 12.6) < 1e-6);

        // The pack a caller asks for reaches the tick thread. This is the whole point of
        // the field: SIM_BATT_* on the autopilot does nothing for a --model json vehicle,
        // so a fleet standing in for 6S 27 Ah aircraft can only get there through here.
        auto spawn4 = client.Post("/vehicles",
                                  "{\"instance\":8,\"battery_capacity_mah\":27000,\"battery_full_v\":25.2,"
                                  "\"battery_empty_v\":19.8,\"battery_hover_a\":48.0}",
                                  "application/json");
        CHECK(spawn4 && spawn4->status == 200);
        CHECK(std::fabs(last_capacity_mah.load() - 27000.0) < 1e-6);
        CHECK(std::fabs(last_full_v.load() - 25.2) < 1e-6);
        CHECK(std::fabs(last_empty_v.load() - 19.8) < 1e-6);
        CHECK(std::fabs(last_hover_a.load() - 48.0) < 1e-6);

        // An empty voltage at or above full would make a draining pack report a rising
        // charge, so it is corrected rather than accepted.
        auto spawn5 = client.Post("/vehicles", "{\"battery_full_v\":25.2,\"battery_empty_v\":30.0}",
                                  "application/json");
        CHECK(spawn5 && spawn5->status == 200);
        CHECK(last_empty_v.load() < last_full_v.load());

        // The spawn's own members are read from the top level of the body. An "instance", a
        // "launch_process" or a pack member inside "camera" (a mode's own members, which the camera
        // parser ignores) is not the vehicle's, however early in the body it comes: the spawn would
        // ask for that instance's slot, and fail if it was taken.
        auto spawn6 = client.Post(
            "/vehicles",
            R"({"camera":{"normal":{"instance":7,"launch_process":true,"battery_capacity_mah":999}},"instance":2})",
            "application/json");
        CHECK(spawn6 && spawn6->status == 200);
        CHECK(last_instance.load() == 2);
        CHECK(!saw_launch_process.load());
        CHECK(std::fabs(last_capacity_mah.load() - 3300.0) < 1e-6);
        // A key written with an escape is the same key; a top-level member of the wrong type is absent.
        auto spawn7 =
            client.Post("/vehicles", R"({"inst\u0061nce":11,"launch_process":"yes"})", "application/json");
        CHECK(spawn7 && spawn7->status == 200 && last_instance.load() == 11 && !saw_launch_process.load());
        // A body that is not JSON keeps spawning by the flat scans it always has.
        auto spawn8 =
            client.Post("/vehicles", R"({"instance": 9, "launch_process": true,})", "application/json");
        CHECK(spawn8 && spawn8->status == 200);
        CHECK(last_instance.load() == 9 && saw_launch_process.load());
        CHECK(last_sim_speedup.load() == 1.0); // no sim_speedup: the wall clock

        // TASK-2763: the --speedup the vehicle's SITL runs at, from the top level of the body.
        auto speed5 = client.Post("/vehicles", R"({"instance":3,"sim_speedup":5})", "application/json");
        CHECK(speed5 && speed5->status == 200 && last_sim_speedup.load() == 5.0);
        auto speed_null =
            client.Post("/vehicles", R"({"instance":3,"sim_speedup":null})", "application/json");
        CHECK(speed_null && speed_null->status == 200 && last_sim_speedup.load() == 1.0);
        auto speed_nested = client.Post(
            "/vehicles", R"({"camera":{"normal":{"sim_speedup":10}},"instance":3})", "application/json");
        CHECK(speed_nested && speed_nested->status == 200 && last_sim_speedup.load() == 1.0);
        // Out of bounds, not a number, or not readable spawns nothing.
        const size_t spawned = spawns.load();
        for (const char *bad : {R"({"sim_speedup":0.5})", R"({"sim_speedup":0})", R"({"sim_speedup":-5})",
                                R"({"sim_speedup":101})", R"({"sim_speedup":"5"})", R"({"sim_speedup":true})",
                                R"({"sim_speedup":1e400})", R"({"sim_speedup": 5,})"}) {
            auto r = client.Post("/vehicles", bad, "application/json");
            CHECK(r && r->status == 400);
        }
        CHECK(spawns.load() == spawned);

        // TASK-3860: the vehicle's airframe. Absent or null is the X quad every caller had before.
        CHECK(speed5 && speed5->body.find(R"("frame":"quad_x")") != std::string::npos);
        CHECK(!last_quadplane.load());
        auto plane = client.Post("/vehicles", R"({"instance":3,"frame":"quadplane"})", "application/json");
        CHECK(plane && plane->status == 200 && last_quadplane.load());
        CHECK(plane && plane->body.find(R"("frame":"quadplane")") != std::string::npos);
        auto frame_null = client.Post("/vehicles", R"({"instance":3,"frame":null})", "application/json");
        CHECK(frame_null && frame_null->status == 200 && !last_quadplane.load());
        // An unknown airframe, an unreadable body that names one, or a quadplane with the server's
        // own arducopter spawns nothing.
        const size_t framed = spawns.load();
        for (const char *bad :
             {R"({"frame":"plane"})", R"({"frame":""})", R"({"frame":1})", R"({"frame":"quadplane",})",
              "{'frame':'quadplane'}", R"({"frame":"quadplane","launch_process":true})"}) {
            auto r = client.Post("/vehicles", bad, "application/json");
            CHECK(r && r->status == 400);
        }
        CHECK(spawns.load() == framed);

        // TASK-2750: where the vehicle starts. Both numbers or neither; null is absent.
        for (const char *good : {R"({"start_north_m":-122.5,"start_east_m":40})",
                                 R"({"start_north_m":1900,"start_east_m":-1900})",
                                 R"({"start_north_m":null,"start_east_m":null})"}) {
            auto r = client.Post("/vehicles", good, "application/json");
            CHECK(r && r->status == 200);
        }
        // Half a point, one off the world's ground, or one that is not two finite numbers spawns
        // nothing, and the answer names the fields.
        const size_t placed = spawns.load();
        for (const char *bad :
             {R"({"start_north_m":5})", R"({"start_east_m":5})", R"({"start_north_m":5,"start_east_m":null})",
              R"({"start_north_m":1900.1,"start_east_m":0})", R"({"start_north_m":0,"start_east_m":-1900.1})",
              R"({"start_north_m":"5","start_east_m":5})", R"({"start_north_m":5,"start_east_m":true})"}) {
            auto r = client.Post("/vehicles", bad, "application/json");
            CHECK(r && r->status == 400 &&
                  r->body.find("start_north_m and start_east_m") != std::string::npos);
        }
        for (const char *bad :
             {R"({"start_north_m":1e400,"start_east_m":0})", R"({"start_north_m":NaN,"start_east_m":0})",
              R"({"start_north_m":0,"start_east_m":Infinity})", R"({"start_east_m":5,})",
              // The same names written with escapes, in a body that does not parse.
              R"({"start_north_\u006d":1e400})", R"({"start\u005Feast_m":1e400})",
              R"({"start_north_\u006d":1e400,"start_\u0065ast_m":0})"}) {
            auto r = client.Post("/vehicles", bad, "application/json");
            CHECK(r && r->status == 400);
        }
        CHECK(spawns.load() == placed);
        auto listed = client.Get("/vehicles");
        CHECK(listed && listed->body.find(R"("frame":"quad_x")") != std::string::npos);

        // Mission checks validate input before reaching the tick thread.
        auto mission_bad =
            client.Post("/mission/check", R"({"waypoints_ned":[[0,0,-10]]})", "application/json");
        CHECK(mission_bad && mission_bad->status == 400);
        CHECK(mission_bad && mission_bad->body.find("at least two waypoints") != std::string::npos);
        CHECK(path_checks.load() == 0);

        // A valid blocked path is parsed, queued, and serialized with the hit details.
        auto mission_hit =
            client.Post("/mission/check", R"({"clearance_m":2.5,"waypoints_ned":[[1,2,-3],[4.5,-6,-7]]})",
                        "application/json");
        CHECK(mission_hit && mission_hit->status == 200);
        CHECK(mission_hit && mission_hit->body.find("\"checked\":true") != std::string::npos);
        CHECK(mission_hit && mission_hit->body.find("\"clear\":false") != std::string::npos);
        CHECK(mission_hit && mission_hit->body.find("\"leg\":1") != std::string::npos);
        CHECK(mission_hit && mission_hit->body.find("\"distance_m\":7.25") != std::string::npos);
        CHECK(mission_hit &&
              mission_hit->body.find("\"position_ned\":[12.00,-3.50,-20.00]") != std::string::npos);
        CHECK(path_checks.load() == 1);
        CHECK(last_waypoint_count.load() == 2);
        CHECK(std::abs(last_clearance.load() - 2.5) < 1e-12);

        // Missing clearance uses the conservative default; an empty hit list is clear only
        // when the tick thread confirms that geometry was available.
        auto mission_clear =
            client.Post("/mission/check", R"({"waypoints_ned":[[9,0,-10],[20,0,-10]]})", "application/json");
        CHECK(mission_clear && mission_clear->status == 200);
        CHECK(mission_clear && mission_clear->body.find("\"checked\":true") != std::string::npos);
        CHECK(mission_clear && mission_clear->body.find("\"clear\":true") != std::string::npos);
        CHECK(mission_clear && mission_clear->body.find("\"hits\":[]") != std::string::npos);
        CHECK(path_checks.load() == 2);
        CHECK(std::abs(last_clearance.load() - 1.0) < 1e-12);

        auto mission_unavailable =
            client.Post("/mission/check", R"({"waypoints_ned":[[8,0,-10],[20,0,-10]]})", "application/json");
        CHECK(mission_unavailable && mission_unavailable->status == 200);
        CHECK(mission_unavailable &&
              mission_unavailable->body.find("\"checked\":false") != std::string::npos);
        CHECK(mission_unavailable && mission_unavailable->body.find("\"clear\":false") != std::string::npos);
        CHECK(path_checks.load() == 3);

        // clearance_m 0 is the bare centreline the gateway's map probe asks for (TASK-2679),
        // not a missing value; only a negative or non-numeric one falls back to the default.
        const std::pair<const char *, double> clearances[] = {
            {R"({"clearance_m":0,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 0.0},
            {R"({"clearance_m": 0.0, "waypoints_ned":[[9,0,-10],[20,0,-10]]})", 0.0},
            {R"({"clearance_m":0.25,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 0.25},
            {"{\"clearance_m\"\r\n:\n 0,\"waypoints_ned\":[[9,0,-10],[20,0,-10]]}", 0.0},
            {R"({"clearance_m":-2,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"clearance_m":null,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"clearance_m":"nan","waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"clearance_m":nan,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"clearance_m":0oops,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"clearance_m":0.5.3,"waypoints_ned":[[9,0,-10],[20,0,-10]]})", 1.0},
            {R"({"waypoints_ned":[[9,0,-10],[20,0,-10]],"clearance_m":0 })", 0.0},
            {R"({"waypoints_ned":[[9,0,-10],[20,0,-10]],"clearance_m":0)", 0.0},
        };
        size_t checks = 3;
        for (const auto &[body, clearance] : clearances) {
            auto mission = client.Post("/mission/check", body, "application/json");
            CHECK(mission && mission->status == 200);
            CHECK(path_checks.load() == ++checks);
            CHECK(last_clearance.load() == clearance);
        }

        // Fitting a fresh pack. The gateway calls this after every landing, because
        // resetting only the autopilot's counter leaves skysim discharging the old pack
        // and the vehicle is retired after one sortie.
        auto battery = client.Post("/vehicles/1/battery/reset", "", "application/json");
        CHECK(battery && battery->status == 200);
        CHECK(battery && battery->body.find("\"ok\":true") != std::string::npos);
        CHECK(battery_resets.load() == 1);
        CHECK(last_battery_id.load() == 1);

        // A vehicle that is not there says so, rather than reporting a pack it did not fit.
        auto battery404 = client.Post("/vehicles/99/battery/reset", "", "application/json");
        CHECK(battery404 && battery404->status == 404);
        CHECK(battery404 && battery404->body.find("no such vehicle") != std::string::npos);
        CHECK(battery_resets.load() == 2);
        CHECK(last_battery_id.load() == 99);

        auto del = client.Delete("/vehicles/1");
        CHECK(del && del->status == 200 && del->body.find("\"ok\":true") != std::string::npos);
        auto del404 = client.Delete("/vehicles/99");
        CHECK(del404 && del404->status == 404);

        auto list = client.Get("/vehicles");
        CHECK(list && list->status == 200);
        CHECK(list && list->body.find("\"frozen\":true") != std::string::npos);
        CHECK(list && list->body.find("\"silent_ticks\":4") != std::string::npos);
        CHECK(list && list->body.find("\"sim_speedup\":5") != std::string::npos);

        auto metrics = client.Get("/metrics");
        CHECK(metrics && metrics->status == 200);
        CHECK(metrics && metrics->body.find("\"tick\":1234") != std::string::npos);
        CHECK(metrics && metrics->body.find("\"freezes\":1") != std::string::npos);
        CHECK(metrics && metrics->body.find("\"world_speedup\":2,") != std::string::npos);
    } // ~ControlServer stops + joins the HTTP thread

    // --- Camera endpoints, camera off. ---
    //
    // No camera_frame callback is the normal headless configuration, not an error
    // state, so the endpoints have to exist and refuse politely rather than 500.
    {
        ControlServer server("127.0.0.1", kCameraPort, queue, snaps);
        httplib::Client client("127.0.0.1", kCameraPort);
        client.set_read_timeout(15, 0);

        auto off = client.Get("/vehicles/1/camera.jpg");
        CHECK(off && off->status == 404);
        CHECK(off && off->body.find("camera disabled") != std::string::npos);
        // Held and checked rather than dereferenced inline: a request that never
        // reached the server yields no response at all, and reading through that
        // crashes the test instead of failing it.
        for (const char *path : {"/vehicles/1/camera.mjpg", "/instances/30/camera.jpg",
                                 "/instances/30/camera.mjpg"}) {
            auto res = client.Get(path);
            CHECK(res && res->status == 404);
        }
    }

    // --- Camera endpoints, camera on. ---
    {
        // Not a real JPEG: these routes move bytes and pick status codes, and
        // whether those bytes decode is test_render's business.
        const std::vector<uint8_t> kCanned{0xFF, 0xD8, 'p', 'i', 'x', 0xFF, 0xD9};
        ControlServer::Snapshots with_camera = snaps;
        with_camera.camera_frame = [kCanned](uint32_t id, uint64_t /*after_seq*/, std::chrono::milliseconds) {
            // The sequence number advances per call so the MJPEG routes see each one as a new
            // frame; they send a frame once and skip repeats.
            static std::atomic<uint64_t> seq{0};
            const uint64_t n = ++seq;
            return id == 1 ? skysim::render::FrameStore::Frame{kCanned, 0.1 * static_cast<double>(n), n}
                           : skysim::render::FrameStore::Frame{};
        };

        ControlServer server("127.0.0.1", kCameraPort, queue, with_camera);
        httplib::Client client("127.0.0.1", kCameraPort);
        client.set_read_timeout(15, 0);

        auto shot = client.Get("/vehicles/1/camera.jpg");
        CHECK(shot && shot->status == 200);
        CHECK(shot && shot->get_header_value("Content-Type") == "image/jpeg");
        CHECK(shot && shot->body.size() == kCanned.size());

        // A vehicle that exists but has not been drawn yet is not an error the
        // caller can fix, but it is not a frame either.
        auto blank = client.Get("/vehicles/2/camera.jpg");
        CHECK(blank && blank->status == 404);
        CHECK(blank && blank->body.find("no frame") != std::string::npos);

        // Addressed by ArduPilot instance, resolved through the vehicle list:
        // instance 30 is vehicle id 1 above.
        auto by_instance = client.Get("/instances/30/camera.jpg");
        CHECK(by_instance && by_instance->status == 200);
        CHECK(by_instance && by_instance->body.size() == kCanned.size());

        auto unknown = client.Get("/instances/99/camera.jpg");
        CHECK(unknown && unknown->status == 404);
        CHECK(unknown && unknown->body.find("no such instance") != std::string::npos);

        // The MJPEG stream never ends, so take the first frame and hang up. What
        // matters is that it is multipart and that a frame arrives inside it.
        const std::string payload(reinterpret_cast<const char *>(kCanned.data()), kCanned.size());
        for (const char *path : {"/vehicles/1/camera.mjpg", "/instances/30/camera.mjpg"}) {
            // Read until the frame's bytes actually arrive, not just its header:
            // stopping at the blank line would pass on a stream that announces a
            // JPEG and then sends nothing.
            std::string got;
            client.Get(path, [&got, &payload](const char *data, size_t len) {
                got.append(data, len);
                return got.find(payload) == std::string::npos;
            });
            CHECK(got.find("--skysimframe") != std::string::npos);
            CHECK(got.find("Content-Type: image/jpeg") != std::string::npos);
            CHECK(got.find(payload) != std::string::npos);
        }
    }

    // Rebind after teardown must work (the port is released, not leaked). Note a LIVE
    // conflict cannot be tested here: httplib sets SO_REUSEPORT, so two servers on one
    // port both bind and the kernel load-balances — don't share --api-port between sims.
    ControlServer server_again("127.0.0.1", kPort, queue, snaps);

    stop = true;
    consumer.join();

    if (g_failures == 0) {
        std::printf("test_api: all checks OK\n");
        return 0;
    }
    std::printf("test_api: %d failure(s)\n", g_failures);
    return 1;
}
