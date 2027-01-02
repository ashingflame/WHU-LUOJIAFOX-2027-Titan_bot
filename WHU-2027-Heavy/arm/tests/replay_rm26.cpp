// Host-only integration fixture. No device handles, serial ports or CAN output.
#include "vt13.hpp"
#include "arm_forward.hpp"
#include "arm_link.hpp"
#include "arm_observation.hpp"
#include "usart.h"
#include <cassert>
#include <cstdlib>
#include <iostream>
#include <iomanip>
#include <string>
using namespace chassis_app;
UART_HandleTypeDef huart10{};
static uint32_t now;
static arm_link::Receiver rx;
static uint8_t original[39];
uint32_t HAL_GetTick() { return now; }
void ChassisInput::receiveRadio(const RadioCommand&,uint32_t) { std::abort(); }
void ChassisInput::invalidateRadio() { std::abort(); }
int HAL_UART_Transmit_DMA(UART_HandleTypeDef* port,const uint8_t* data,uint16_t n) {
    assert(port==&huart10 && n==39 && !std::memcmp(data,original,n));
    for(unsigned j=0;j<n;j++) {
        const bool accepted=rx.feed(data[j],now);
        assert(accepted==(j==38));
    }
    return HAL_OK;
}
int main() {
    ChassisInput input;
    Vt13Receiver vt;
    std::string hex;
    unsigned count=0, ready=0;
    std::cout<<std::setprecision(10);
    while(std::cin>>now>>hex) {
        if(hex.size()!=78 || hex.find_first_not_of("0123456789abcdefABCDEF")!=std::string::npos) return 2;
        for(int j=0;j<39;j++) original[j]=uint8_t(std::stoul(hex.substr(2*j,2),nullptr,16));
        for(auto x:original) vt.feed(x,input,now);
        serviceArmTx(now);
        if(g_arm_relay.started!=++count) return 3;
        HAL_UART_TxCpltCallback(&huart10);
        // First stamp establishes the baseline. Later stamps must advance.
        if(rx.transport_fresh(now)!=(count>1)) return 4;
        ready+=rx.fresh(now);
        float q[6]={};
        for(unsigned ch=0;ch<6;ch++) q[arm::node_by_channel[ch]-1]=rx.sample.q[ch];
        std::cout<<now<<" "<<int(rx.sample.online)<<" "<<int(rx.sample.flags);
        for(float x:q) std::cout<<" "<<x;
        std::cout<<'\n';
    }
    std::cerr<<"relay="<<g_arm_relay.completed<<" arm="<<rx.frames_0302
             <<" rejected="<<rx.rejected<<" stale="<<rx.stale
             <<" invalid="<<rx.invalid<<" healthy="<<ready<<'\n';
    return count && count==g_arm_relay.completed && count==rx.frames_0302
        && !rx.stale && !rx.rejected ? 0:5;
}
