"""Isolated regression for the two SITL ground guards, distinct from the ROS flights.

Use the compiled expressions from each SIM_Aircraft.cpp with flat, fixed ground.
Only the vertical component of the 1 kHz Euler step is represented here.
"""
from pathlib import Path
import subprocess as sp
import sys
import tempfile

upstream, v1, v2 = [Path(p).resolve() for p in sys.argv[1:]]
path = Path('libraries/SITL/SIM_Aircraft.cpp')


def between(src, begin, end):
    return src.split(begin, 1)[1].split(end, 1)[0]


def extract(folder, name, patch):
    source = folder / path
    source.parent.mkdir(parents=True, exist_ok=True)
    source.write_bytes(upstream.read_bytes())
    if patch:
        sp.run(['git', 'apply', '--check', str(patch)], cwd=folder, check=True)
        sp.run(['git', 'apply', str(patch)], cwd=folder, check=True)
    src = source.read_text()
    hagl = between(src, 'float Aircraft::hagl() const\n{', '\n}')
    ground = between(src, 'bool Aircraft::on_ground() const\n{', '\n}')
    dyn = src.split('void Aircraft::update_dynamics(', 1)[1]
    support = between(dyn, 'accel_earth += Vector3f(0.0f, 0.0f, GRAVITY_MSS);',
                      '// work out acceleration as seen')
    clamp = between(dyn, 'last_ground_contact_ms = AP_HAL::millis();\n        }',
                    '// get speed of ground movement')
    stop = between(dyn, 'velocity_ef.y = gnd_movement.y;', 'gyro.zero();')
    assert 'velocity_ef += accel_earth * delta_time;' in dyn
    assert 'position += (velocity_ef * delta_time).todouble();' in dyn
    assert 'velocity_ef.z = 0.0f;' in stop
    return """
    State NAME(State state, float az, int count, int ground_behavior=1) {
        struct {float z;} velocity_ef{state.v};
        struct {double z;} position{state.z};
        auto hagl = [&]() -> float { HAGL };
        auto on_ground = [&]() -> bool { GROUND };
        for (int i=0; i<count; ++i) {
            struct {float z;} accel_earth{az};
            SUPPORT
            velocity_ef.z += accel_earth.z * 0.001f;
            position.z += velocity_ef.z * 0.001f;
            if (on_ground()) {
                CLAMP
                if (ground_behavior == GROUND_BEHAVIOR_NO_MOVEMENT) {
                    STOP
                }
            }
        }
        return {position.z, velocity_ef.z};
    }
    """.replace('NAME', name).replace('HAGL', hagl).replace('GROUND }', ground + '\n }').replace(
        'SUPPORT', support).replace('CLAMP', clamp).replace('STOP', stop)


header = """
#include <cassert>
#include <cmath>
#include <iostream>
constexpr int GROUND_BEHAVIOR_NO_MOVEMENT=1;
constexpr float ground_level=0, frame_height=0;
struct { int alt=0; } home;
float ground_height_difference(){return 0;}
struct State { double z; float v; };
"""
cases = r"""
int main() {
    State old = original({}, -1, 50), a = first({}, -1, 50), b = second({}, -1, 50);
    std::cout << "50ms lift in mm (original, V1, V2): " << -old.z*1000 << " " << -a.z*1000 << " " << -b.z*1000 << std::endl;
    assert(old.z == 0 && old.v < -0.049 && std::abs(b.z + 0.001275) < 1e-8 && a.z == b.z);
    State residual{0,-0.002f};
    State c = first(residual, 9.80665f, 250), d = second(residual, 9.80665f, 250);
    std::cout << "250ms after contact, V1 and V2: up mm=" << -1000*c.z << "," << -1000*d.z
              << " up mm/s=" << -1000*c.v << "," << -1000*d.v << std::endl;
    assert(c.z < -0.00049 && c.v < 0 && d.z==0 && d.v==0);
    for(float decel : {1.0f, 5.0f, 9.80665f}) {
        for(float speed : {0.0f, 0.0001f, 0.001f, 0.002f, 0.01f}) {
            State t = second({0,-speed}, decel, 1000);
            assert(t.z == 0 && t.v == 0);
        }
    }
    for(auto s: {State{0,0},State{-0.0003,0.03f},State{-0.002,1.5f}}) {
        State t=second(s, 9.80665f, 100);
        assert(t.z==0 && t.v==0);
    }
    for(int mode : {0,2}) {
        for(float az: {-1.f,9.80665f}) {
            State u=original(residual,az,100,mode), v=second(residual,az,100,mode);
            assert(u.z==v.z && u.v==v.v);
        }
    }
    std::cout << "PASS vertical guards: lift, residual speed, rest, landing, other modes" << std::endl;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    code = header
    for name, patch in [('original', None), ('first', v1), ('second', v2)]:
        code += extract(root / name, name, patch)
    (root / 'test.cpp').write_text(code + cases)
    sp.run(['g++', '-std=c++17', 'test.cpp', '-o', 'guard-test'], cwd=root, check=True)
    sp.run(['./guard-test'], cwd=root, check=True)
