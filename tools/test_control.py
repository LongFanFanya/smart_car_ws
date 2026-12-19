"""从现有视觉节点直接编译控制核心。运行短程理想运动学闭环和丢帧回归。"""
import pathlib
import subprocess
import tempfile

root = pathlib.Path(__file__).resolve().parents[1]
src = (root/"src/car_vision/src/vision_follow_node.cpp").read_text()
core = src.split("// BEGIN CONTROL CORE")[1].split("// END CONTROL CORE")[0]
program = src.split('#include "rclcpp')[0] + core + r"""
#include <cassert>
#include <iostream>
int main() {
    using namespace vision_follow;
    Parameters p;
    p.wheelbase=.144; p.target_depth=.8; p.resume_margin=.01; p.max_speed=.15;
    Controller ctl(p);
    assert(ctl.step(0).speed==0.);
    double d=1.65;
    for(int i=1;i<=340;++i){
        double t=i*.05;
        ctl.observe(true,d,0.,t);
        auto cmd=ctl.step(t);
        assert(cmd.speed>=0 && cmd.speed<=.150001 && cmd.yaw_rate==0.);
        d-=cmd.speed*.05;
    }
    assert(d>=.75 && d<=.85 && ctl.step(17.05).speed==0.);
    std::cout<<"理想闭环（无执行延迟） 1.65 m → "<<d<<" m，目标带 0.75–0.85 m\n";
    for(double sign : {-1.,1.}){
        Controller turn(p);
        for(int i=0;i<10;i++){
            turn.observe(true,1.7,sign*.6,i*.05);
            auto cmd=turn.step(i*.05);
            assert(cmd.speed>0 && cmd.yaw_rate*sign<0);
            assert(std::abs(cmd.yaw_rate)<=cmd.speed*.80001);
        }
        assert(turn.step(1.05).speed==0);
        turn.observe(true,NAN,.1,1.1);
        assert(turn.step(1.1).speed==0);
    }
    std::cout<<"C++ 转向、限曲率、无效深度、消息超时通过\n";
}
"""
with tempfile.TemporaryDirectory() as folder:
    code = pathlib.Path(folder)/"controller.cpp"
    exe = pathlib.Path(folder)/"check"
    code.write_text(program)
    subprocess.run(["c++","-std=c++17",str(code),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
