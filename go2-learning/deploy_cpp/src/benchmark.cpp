#include "observation.hpp"
#include <cmath>
#include <deque>
#include <iostream>
#include <memory>

int main(int argc, char** argv) try {
    if (argc != 3) {
        std::cerr << "Usage: go2_bench go2_flat.mjb actor_static.onnx\n";
        return 2;
    }
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_loadModel(argv[1], nullptr), mj_deleteModel);
    if (!m || !m->nkey || m->nu != 12 || std::abs(m->opt.timestep-.005)>1e-9)
        throw std::runtime_error("Expected Go2 flat 200 Hz");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
    if (!d) return 3;
    const int base = mj_name2id(m.get(), mjOBJ_BODY, "base");
    if (base < 0) return 4;
    Policy policy(argv[2]);
    struct Stage { const char* name; Command cmd; };
    const Stage stages[] = {
        {"stand",{}}, {"forward",{1,0,0}}, {"back",{-.5f,0,0}}, {"left",{0,.5f,0}},
        {"right",{0,-.5f,0}}, {"turn",{0,0,1}}, {"curve",{.6f,0,.6f}}, {"stop",{}}
    };
    std::cout << "delay_ms,stage,cmd_x,cmd_y,cmd_yaw,body_vx,body_vy,body_wz,world_vx,xy_rmse,yaw_rmse,min_z\n";
    for (int delay : {0,1,2,4}) {
        mj_resetDataKeyframe(m.get(),d.get(),0);
        Action issued{};
        std::deque<Action> queue(delay, Action{});
        for (const auto& stage : stages) {
            double vx=0,vy=0,wz=0,wx=0,xy2=0,yaw2=0,min_z=d->qpos[2];
            for (int i=0;i<600;++i) {
                if (i%4==0) {
                    mj_forward(m.get(),d.get());
                    issued=policy.predict(build_observation(*m,*d,stage.cmd,issued));
                }
                queue.push_back(issued);
                for (int j=0;j<12;++j)
                    d->ctrl[j]=m->key_qpos[7+j]+.25*queue.front()[j];
                queue.pop_front();
                mj_step(m.get(),d.get());
                min_z=std::min(min_z,d->qpos[2]);
                if (i<200 || i%4!=3) continue;
                mj_forward(m.get(),d.get());
                mjtNum v[6];
                mj_objectVelocity(m.get(),d.get(),mjOBJ_XBODY,base,v,1);
                mjtNum check[3];
                mju_mulMatTVec3(check,d->xmat+9*base,d->qvel);
                for (int k=0;k<3;++k)
                    if (std::abs(check[k]-v[3+k])>1e-6 || std::abs(d->qvel[3+k]-v[k])>1e-6)
                        throw std::runtime_error("Base velocity frame mismatch");
                vx+=v[3]; vy+=v[4]; wz+=v[2]; wx+=d->qvel[0];
                xy2+=std::pow(v[3]-stage.cmd[0],2)+std::pow(v[4]-stage.cmd[1],2);
                yaw2+=std::pow(v[2]-stage.cmd[2],2);
            }
            std::cout << delay*5 << ',' << stage.name;
            for (float c:stage.cmd) std::cout << ',' << c;
            for (double n:{vx/100,vy/100,wz/100,wx/100,std::sqrt(xy2/100),std::sqrt(yaw2/100),min_z})
                std::cout << ',' << n;
            std::cout << '\n';
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
