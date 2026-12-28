#include "control.hpp"
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>

namespace {
void expect(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
void near(double a,double b,double tolerance=1e-5) { expect(std::abs(a-b)<tolerance,"numeric mismatch"); }
template<class F> void rejects(F action) {
  bool threw=false;
  try { action(); } catch(const std::exception&) { threw=true; }
  expect(threw,"invalid input accepted");
}
uint16_t crc(const uint8_t* data,size_t size) {
  uint16_t value=0;
  for(size_t i=0;i<size;++i) {
    value^=data[i];
    for(int bit=0;bit<8;++bit) value=(value>>1)^((value&1)?0x8408:0);
  }
  return value;
}
}
int main(int argc,char** argv) {
  try {
    expect(argc==3,"legacy and final_rc map paths required");
    const auto mapping=colt::loadMap(argv[1]);
    expect(mapping.size()==12,"expected 12 motors");
    const int ids[]={2,0,1,5,3,4,8,6,7,11,9,10};
    for(size_t i=0;i<mapping.size();++i) {
      expect(mapping[i].id==ids[i],"incorrect joint ID");
      expect(mapping[i].port=="/dev/ttyUSB"+std::to_string(i/3),"incorrect bus");
    }
    const double r=colt::gearRatio(),pi=std::acos(-1.);
    near(r,6.33);
    const colt::Setpoint set{0.1,0.2,1,5,0.2};
    auto cmd=colt::command(mapping[0],set,true);
    near(cmd.q,0.1*r); near(cmd.dq,0.2*r); near(cmd.tau,1/r);
    near(cmd.kp,5/(r*r)); near(cmd.kd,0.2/(r*r));
    expect(cmd.mode==1 && cmd.id==2,"incorrect mode or ID");
    auto reverse=mapping[0]; reverse.direction=-1;
    const auto reversed=colt::command(reverse,set,true);
    near(reversed.q,-cmd.q); near(reversed.dq,-cmd.dq); near(reversed.tau,-cmd.tau); near(reversed.kp,cmd.kp);
    const auto geared=colt::loadMap(argv[2]);
    expect(geared.size()==12,"expected 12 final_rc motors");
    for (size_t i=0;i<geared.size();++i) {
      const bool knee=i%3==2;
      expect(geared[i].direction==(knee ? -1 : 1),"geared direction mismatch");
      near(geared[i].externalReduction,knee ? 2 : 1);
      near(colt::gearRatio(geared[i]),r*(knee ? 2 : 1));
      const auto reduced=colt::command(geared[i],set,true);
      const double total=r*(knee ? 2 : 1),sign=knee ? -1 : 1;
      near(reduced.q,sign*set.q*total); near(reduced.dq,sign*set.dq*total);
      near(reduced.tau,sign*set.tau/total); near(reduced.kp,set.kp/(total*total));
      near(reduced.kd,set.kd/(total*total));
    }
    const auto kneeLimit=colt::command(geared[2],{0,0,40,0,0},true);
    near(kneeLimit.tau,-40/(2*r));  // 40 Nm knee = -20 Nm motor output = -40/(2*r) rotor.
    auto stop=colt::command(mapping[0],set,false);
    expect(stop.mode==0 && stop.q==0 && stop.dq==0 && stop.tau==0 && stop.kp==0 && stop.kd==0,"stop fields");
    auto invalid=set; invalid.q=std::numeric_limits<double>::quiet_NaN();
    rejects([&]{colt::command(mapping[0],invalid,true);});
    near(colt::blend(0),0); near(colt::blend(1),1); near(colt::blend(0.5),0.5);
    near(colt::blendRate(0,2),0); near(colt::blendRate(1,2),0); near(colt::blendRate(0.5,2),0.75);
    near(colt::envelope(0,3,0.5),0); near(colt::envelope(1,3,0.5),1); near(colt::envelope(3,3,0.5),0);
    // Check real SDK serialization against independently computed wire fields.
    cmd.q=2*pi; cmd.dq=2*pi; cmd.tau=1; cmd.kp=1; cmd.kd=0.1;
    cmd.modify_data(&cmd);
    expect(cmd.hex_len==17,"command size");
    ControlData_t wire{};
    std::memcpy(&wire,cmd.get_motor_send_data(),sizeof(wire));
    expect(wire.head[0]==0xFE && wire.head[1]==0xEE,"command header");
    expect(wire.mode.id==2 && wire.mode.status==1,"command address/mode");
    expect(wire.comd.tor_des==256,"wire torque scaling");
    expect(std::abs(wire.comd.spd_des-256)<=1,"wire speed scaling");
    expect(std::abs(wire.comd.pos_des-32768)<=1,"wire position scaling");
    expect(std::abs(int(wire.comd.k_pos)-1280)<=1,"wire kp scaling");
    expect(wire.CRC16==crc(cmd.get_motor_send_data(),15),"command CRC");
    MotorData data; data.motorType=colt::motorType;
    MotorData_t reply{};
    reply.head[0]=0xFD; reply.head[1]=0xEE;
    reply.mode.id=2; reply.mode.status=1;
    reply.fbk.torque=256; reply.fbk.speed=256; reply.fbk.pos=32768; reply.fbk.temp=28;
    reply.CRC16=crc(reinterpret_cast<const uint8_t*>(&reply),14);
    std::memcpy(data.get_motor_recv_data(),&reply,sizeof(reply));
    expect(data.extract_data(&data) && data.correct,"SDK decode failed");
    colt::checkReply(mapping[0],data,1);
    const auto output=colt::feedback(mapping[0],data);
    near(output.q,2*pi/r); near(output.dq,2*pi/r); near(output.tau,r);
    const auto kneeFeedback=colt::feedback(geared[2],data);
    near(kneeFeedback.q,-data.q/(2*r)); near(kneeFeedback.dq,-data.dq/(2*r));
    near(kneeFeedback.tau,-data.tau*2*r);
    rejects([&]{colt::checkReply(mapping[1],data,1);});
    rejects([&]{colt::checkReply(mapping[0],data,0);});
    data.get_motor_recv_data()[14]^=1;
    expect(!data.extract_data(&data),"bad CRC accepted");
    // CSV rejects duplicate bus IDs, duplicate names, broadcast IDs and bad directions.
    char path[]="/tmp/colt_motor_map_XXXXXX";
    const int fd=mkstemp(path); expect(fd>=0,"mkstemp failed"); close(fd);
    for(const auto& content:{"a,/dev/x,0,1\nb,/dev/x,0,1\n","a,/dev/x,15,1\n","a,/dev/x,0,0\n",
                             "a,/dev/x,0,1\na,/dev/y,1,1\n","a,/dev/x,0x,1\n",
                             "a,/dev/x,0,1,0\n","a,/dev/x,0,1,-2\n","a,/dev/x,0,1,nan\n",
                             "a,/dev/x,0,1,inf\n","a,/dev/x,0,1,2x\n"}) {
      {std::ofstream file(path); file<<content;}
      rejects([&]{colt::loadMap(path);});
    }
    unlink(path);
    std::cout<<"PASS: mapping, conversions, limits, trajectories, actual SDK wire encoding/decoding and CRC\n";
    return 0;
  } catch(const std::exception& error) { std::cerr<<"TEST FAILED: "<<error.what()<<'\n'; return 1; }
}
