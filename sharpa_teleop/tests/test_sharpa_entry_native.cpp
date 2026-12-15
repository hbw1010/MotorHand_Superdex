#include "hands/sharpa/entry_options.hpp"
#include <iostream>
#include <stdexcept>
using namespace motorhand::native::sharpa;
void check(bool x){if(!x)throw std::runtime_error("Sharpa入口参数回归失败");}
template<class F>void rejects(F f){bool failed=false;try{f();}catch(const std::exception&){failed=true;}check(failed);}
int main(){try{
    const std::vector<std::string> home{"servo-home","--execute","--serial","TEST-SN",
        "--hand","right","--glove-model","16dof","--mapping","test.json","--approved-firmware","3.0.10"};
    const auto real_home=parse_options(home);
    check(real_home.execute&&!real_home.simulation&&!real_home.feedback&&real_home.serial=="TEST-SN");
    const auto fake_home=parse_options({"servo-home","--simulation","--fake-glove","--glove-model","16dof"});
    check(fake_home.simulation&&fake_home.fake_glove&&!fake_home.execute);
    for (std::size_t i=1;i<home.size();i+=i==1?1:2) {
        auto missing=home;
        missing.erase(missing.begin()+i,missing.begin()+i+(i==1?1:2));
        rejects([&]{parse_options(missing);});
    }
    for (const auto* flag:{"--feedback","--no-glove-home","--with-object","--fake-glove","--simulation"}) {
        auto extra=home;extra.push_back(flag);
        rejects([&]{parse_options(extra);});
    }
    rejects([]{parse_options({"servo-home","--simulation"});});
    rejects([]{parse_options({"servo-home","--simulation","--fake-glove","--trajectory","foo"});});
    rejects([]{parse_options({"servo-home","--simulation","--fake-glove","--output","foo"});});
    auto sim=parse_options({"sim","--duration","1"});
    check(sim.simulation&&sim.fake_glove&&!sim.execute&&sim.duration_s==1&&!sim.object&&sim.hardness==.3);
    check(parse_options({"sim","--with-object"}).object);
    auto live=parse_options({"force-contact","--serial","EXPLICIT-SN","--execute"});
    check(live.execute&&live.serial=="EXPLICIT-SN"&&!live.simulation&&live.feedback&&live.hardness==.3);
    check(parse_options({"force-contact","--feedback-hardness","0.4"}).hardness==.4);
    check(parse_options({"force-contact","--simulation","--fake-glove"}).hardness==.3);
    check(parse_options({"force-contact","--feedback-hardness","0.8","--simulation"}).hardness==.8);
    auto virtual_hand=parse_options({"sim-teleop"});
    check(virtual_hand.simulation&&!virtual_hand.fake_glove&&!virtual_hand.feedback&&!virtual_hand.object);
    rejects([]{parse_options({"teleop","--rate","0"});});
    rejects([]{parse_options({"teleop","--hand","both"});});
    rejects([]{parse_options({"replay"});});
    rejects([]{parse_options({"teleop","--duration","nan"});});
    rejects([]{parse_options({"teleop","--unknown"});});
    std::cout<<"Sharpa入口参数回归通过\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
