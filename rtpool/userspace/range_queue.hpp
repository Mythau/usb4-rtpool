#pragma once
#include "linux_link.hpp"
#include "range-uapi.h"
#include <array>
#include <atomic>
#include <endian.h>
#include <algorithm>
namespace rtpool {
struct RangeTxDone {rtpool_range_tx tx;uint64_t ticket;};
struct RangeRx {rtpool_range_event event;rtpool_range_header header;};
class RangeQueue {
    LinuxLink& link_;unsigned char* rx_;uint64_t epoch_,peer_epoch_,wire_id_{},rx_wire_id_{};
    struct Flight{rtpool_range_tx tx{};uint64_t ticket{};};
    struct Held{RangeRx rx{};bool consumed{};};
    std::array<Flight,frames> flight_{};std::array<Held,frames> held_{};
    std::array<bool,frames> busy_{};
    uint64_t tx_head_{},tx_tail_{},rx_head_{},rx_tail_{};
    unsigned descriptors_{},tx_cursor_{},rx_cursor_{},rx_owned_{};
    static void require(bool b,const char* s){if(!b)throw std::runtime_error(s);}
    static unsigned count(uint64_t offset,unsigned bytes){return 1+((offset%4096+bytes+4095)/4096);}
public:
    using Receive=RangeRx;
    using Done=RangeTxDone;
    uint64_t tx_messages{},rx_messages{},tx_bytes{},rx_bytes{},tx_frames{},rx_frames{},range_waits{},descriptor_waits{};
    RangeQueue(LinuxLink& link,unsigned char* rx,uint64_t epoch,uint64_t peer_epoch):link_(link),rx_(rx),epoch_(epoch),peer_epoch_(peer_epoch){}
    int fd() const{return link_.fd();}
    const usb4::ChannelMapping& mapping()const{return link_.mapping();}
    uint64_t epoch() const{return epoch_;}
    uint64_t next_id() const{return wire_id_+1;}
    bool empty()const{return tx_head_==tx_tail_&&rx_head_==rx_tail_;}
    bool tx_empty()const{return tx_head_==tx_tail_;}
    unsigned rx_owned_frames()const{return rx_owned_;}
    unsigned tx_descriptors()const{return descriptors_;}
    unsigned blocked(uint64_t offset,unsigned bytes)const{
        require(bytes&&offset<frames*4096ull&&bytes<=frames*4096ull-offset,"diagnostic range bounds");
        if(count(offset,bytes)>frames-1-descriptors_)return 32;
        for(unsigned i=offset/4096;i<=(offset+bytes-1)/4096;++i)if(busy_[i])return 16;
        return 0;
    }
    bool can_submit(uint64_t offset,unsigned bytes){
        require(bytes&&offset<frames*4096ull&&bytes<=frames*4096ull-offset,"TX range bounds");
        unsigned n=count(offset,bytes);require(n<frames,"TX descriptor extent");
        if(n>frames-1-descriptors_){++descriptor_waits;return false;}
        unsigned first=offset/4096,last=(offset+bytes-1)/4096;
        for(unsigned i=first;i<=last;++i)if(busy_[i]){++range_waits;return false;}
        return true;
    }
    void submit(uint64_t offset,unsigned bytes,uint64_t flow,uint64_t sequence,uint64_t logical,uint64_t ticket){
        require(can_submit(offset,bytes),"TX admission without space/ownership");
        rtpool_range_tx tx{epoch_,offset,wire_id_+1,flow,sequence,logical,bytes,0,0,0};
        require(ioctl(fd(),RTPOOL_RANGE_TX,&tx)==0,"range submit ioctl");
        require(tx.first==tx_cursor_&&tx.nframes==count(offset,bytes),"descriptor order differs from payload range");
        wire_id_=tx.id;tx_cursor_=(tx_cursor_+tx.nframes)%frames;
        for(unsigned p=offset/4096;p<=(offset+bytes-1)/4096;++p)busy_[p]=true;
        descriptors_+=tx.nframes;require(tx_tail_-tx_head_<frames,"TX completion capacity");flight_[tx_tail_++%frames]={tx,ticket};
    }
    template<class TX,class RX> unsigned progress(TX&& done,RX&& receive){
        rtpool_range_event events[16];tbstream_zc_reap reap{16,0,reinterpret_cast<uintptr_t>(events)};
        int n=ioctl(fd(),RTPOOL_RANGE_REAP,&reap);if(n<0&&errno==EAGAIN)return 0;require(n>=0,"range reap ioctl");
        std::atomic_thread_fence(std::memory_order_acquire);
        for(int i=0;i<n;++i){auto e=events[i];require(e.epoch==epoch_&&!e.reserved,"completion epoch/reserved");
            if(e.type==TBSTREAM_ZC_EV_TX_DONE){
                require(tx_head_<tx_tail_,"unexpected TX completion");auto f=flight_[tx_head_++%frames];
                require(e.id==f.tx.id&&e.offset==f.tx.offset&&e.bytes==f.tx.bytes&&e.first==f.tx.first&&e.nframes==f.tx.nframes,"TX completion identity/range");
                for(unsigned p=e.offset/4096;p<=(e.offset+e.bytes-1)/4096;++p){require(busy_[p],"TX ownership double release");busy_[p]=false;}
                descriptors_-=e.nframes;++tx_messages;tx_bytes+=e.bytes;tx_frames+=e.nframes;done(RangeTxDone{f.tx,f.ticket});
            }else{
                require(e.type==TBSTREAM_ZC_EV_RX&&e.first==rx_cursor_&&e.nframes>=2&&e.nframes<frames&&e.id==rx_tail_+1,"RX geometry/lease order");
                require(rx_tail_-rx_head_<frames&&rx_owned_+e.nframes<=frames,"RX ownership capacity");
                RangeRx r{e,{}};memcpy(&r.header,rx_+e.first*4096,sizeof r.header);auto& h=r.header;
                require(le32toh(h.magic)==RTPOOL_RANGE_MAGIC&&le32toh(h.version)==RTPOOL_RANGE_VERSION&&le64toh(h.epoch)==peer_epoch_,"RX wire version/epoch");
                require(le64toh(h.id)>rx_wire_id_&&le32toh(h.bytes)==e.bytes&&le32toh(h.first_len)==e.first_len,"RX transfer identity/length");
                uint64_t offset=le64toh(h.source_offset);
                require(e.bytes&&offset<frames*4096ull&&e.bytes<=frames*4096ull-offset&&count(offset,e.bytes)==e.nframes&&e.first_len==std::min<uint64_t>(e.bytes,4096-offset%4096),"RX source/segment geometry");
                rx_wire_id_=le64toh(h.id);
                held_[rx_tail_++%frames]={r,false};rx_owned_+=e.nframes;rx_cursor_=(rx_cursor_+e.nframes)%frames;
                ++rx_messages;rx_bytes+=e.bytes;rx_frames+=e.nframes;receive(r);
            }
        }
        return n;
    }
    template<class F> void spans(const RangeRx& r,F&& f)const{
        unsigned remain=r.event.bytes,logical=0;
        for(unsigned i=1;i<r.event.nframes;++i){unsigned len=std::min(remain,i==1?r.event.first_len:4096u),slot=(r.event.first+i)%frames;
            require(len>0,"empty RX span");f(rx_+slot*4096,len,logical,slot);remain-=len;logical+=len;}
        require(!remain,"RX span sum");
    }
    void consume(uint64_t id){require(id>rx_head_&&id<=rx_tail_,"stale RX ownership");auto& h=held_[(id-1)%frames];require(h.rx.event.id==id&&!h.consumed,"double consumer release");h.consumed=true;}
    template<class Released> unsigned release_ready(Released&& released){unsigned n=0;
        while(rx_head_<rx_tail_){auto& h=held_[rx_head_%frames];if(!h.consumed)break;auto e=h.rx.event;
            rtpool_rx_release release{epoch_,e.id,e.first,e.nframes};require(ioctl(fd(),RTPOOL_RANGE_RELEASE,&release)==0,"RX lease release ioctl");
            rx_owned_-=e.nframes;++rx_head_;++n;released(h.rx);}
        return n;
    }
    unsigned release_ready(){return release_ready([](const RangeRx&){});}
    void close(){require(empty()&&!descriptors_&&!rx_owned_,"range retire before drain");link_.retire();}
};
}
