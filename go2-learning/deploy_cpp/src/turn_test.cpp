#include "observation.hpp"
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

int main(int argc, char** argv) try {
    if (argc != 3) throw std::runtime_error("go2_turn_test scene.mjb actor.onnx");
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_loadModel(argv[1], nullptr), mj_deleteModel);
    if (!m || !m->nkey || m->nu != 12 || std::abs(m->opt.timestep-.005)>1e-9)
        throw std::runtime_error("Expected Go2 200 Hz");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
    if (!d) return 3;
    Policy policy(argv[2]);
    std::vector<Command> cases{{}, {.017f,0,.004f}, {-.082f,0,.046f}, {.08f,0,.015f}};
    for (float rate : {.02f,.05f,.08f,.099f,.1f,.101f,.12f,.14f,.2f,.3f,.5f,.8f,1.f})
        for (float sign : {1.f,-1.f}) cases.push_back({0,0,sign*rate});
    std::cout << "vx,wz,start_tick,mode,phase_active,mean_yaw_rate,yaw_delta_deg,drift_m\n";
    for (const auto& cmd : cases) for (int warm : {150,160,170}) {
        bool active = false;
        for (int variant=0; variant<2; ++variant) {
            mj_resetDataKeyframe(m.get(), d.get(), 0);
            Action last{};
            double yaw_delta=0, x=0, y=0;
            auto yaw = [&]() {
                auto q = d->qpos+3;
                return std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
            };
            for (int i=-warm; i<300; ++i) {
                mj_forward(m.get(), d.get());
                const Command input = i<0 ? Command{} : cmd;
                auto obs = build_observation(*m,*d,input,last);
                for (int j=0;j<3;++j)
                    if (obs[6+j]!=input[j]) throw std::runtime_error("Command changed");
                if (i==0 && !variant) active = std::hypot(obs[9],obs[10])>.5;
                if (i>=0 && variant) {
                    double angle = 2*mjPI*std::fmod(d->time,.6)/.6;
                    obs[9] = active ? 0 : std::sin(angle);
                    obs[10] = active ? 0 : std::cos(angle);
                }
                last = policy.predict(obs);
                for (int j=0;j<12;++j) d->ctrl[j]=m->key_qpos[7+j]+.25*last[j];
                if (i==100) { x=d->qpos[0]; y=d->qpos[1]; }
                double before=yaw();
                for(int j=0;j<4;++j) mj_step(m.get(),d.get());
                if (i>=100) yaw_delta+=std::remainder(yaw()-before,2*mjPI);
            }
            std::cout << cmd[0] << ',' << cmd[2] << ',' << warm << ','
                      << (variant?"toggle":"normal") << ',' << (active!=bool(variant)) << ','
                      << yaw_delta/4 << ',' << yaw_delta*180/mjPI << ','
                      << std::hypot(d->qpos[0]-x,d->qpos[1]-y) << '\n';
        }
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
