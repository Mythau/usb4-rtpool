#include "unified_channel.hpp"
#include "range-uapi.h"
#include <deque>
#include <vector>
#include <iostream>
#include <functional>
#include <cstring>
#include <map>
static void check(bool b,const char* s){if(!b)throw std::runtime_error(s);}
static void rejects(const std::function<void()>& f){bool caught=false;try{f();}catch(const std::exception&){caught=true;}check(caught,"expected rejection");}
static unsigned char value(unsigned id,unsigned flow,unsigned pos){return (id*17+flow*41+pos*13+(pos>>8))%251;}
struct Mock {
 struct Receive {rtpool_range_event event{};rtpool_range_header header{};};
 struct Done {struct {uint64_t offset;unsigned bytes;} tx;uint64_t ticket;};
 struct Packet {unsigned offset,bytes,nframes;uint64_t flow,sequence,logical,ticket;};
 struct Held {Receive event;std::vector<unsigned char> bytes;bool consumed{};};
 usb4::ChannelMapping map{{1,1},{1,2},0,0,4*1024*1024,true};Mock* peer{};std::vector<unsigned char>* source{};
 std::deque<Packet> pending;std::deque<Done> dones;std::deque<Receive> incoming;std::deque<Held> held;
 std::array<bool,1024> busy{};uint64_t lease{};unsigned descriptors{},owned{},highwater{};bool blocked{},hold_wire{},throw_after_accept{},delay_done{};
 const auto& mapping()const{return map;}
 static unsigned frame_count(unsigned o,unsigned n){return 1+(o%4096+n+4095)/4096;}
 bool can_submit(unsigned o,unsigned n){if(blocked||descriptors+frame_count(o,n)>1023)return false;for(unsigned p=o/4096;p<=(o+n-1)/4096;++p)if(busy[p])return false;return true;}
 void submit(unsigned offset,unsigned bytes,uint64_t flow,uint64_t sequence,uint64_t logical,uint64_t ticket){check(can_submit(offset,bytes),"mock can");unsigned n=frame_count(offset,bytes);descriptors+=n;for(unsigned p=offset/4096;p<=(offset+bytes-1)/4096;++p)busy[p]=true;pending.push_back({offset,bytes,n,flow,sequence,logical,ticket});if(throw_after_accept)throw std::runtime_error("accepted then uncertain");}
 bool pump(){if(blocked||hold_wire||pending.empty())return false;auto p=pending.front();if(peer->owned+p.nframes>1024)return false;pending.pop_front();Receive r{};r.event.id=++peer->lease;r.event.bytes=p.bytes;r.event.nframes=p.nframes;
  r.header.flow=htole64(p.flow);r.header.sequence=htole64(p.sequence);r.header.logical_offset=htole64(p.logical);r.header.source_offset=htole64(p.offset);
  peer->owned+=p.nframes;peer->highwater=std::max(peer->highwater,peer->owned);peer->held.push_back({r,std::vector<unsigned char>(source->begin()+p.offset,source->begin()+p.offset+p.bytes),false});peer->incoming.push_back(r);dones.push_back({{p.offset,p.bytes},p.ticket});return true;}
 template<class TX,class RX> unsigned progress(TX&& tx,RX&& rx){unsigned n=0;while(n<16&&!incoming.empty()){auto r=incoming.front();incoming.pop_front();rx(r);++n;}
  while(n<16&&!delay_done&&!dones.empty()){auto d=dones.front();dones.pop_front();descriptors-=frame_count(d.tx.offset,d.tx.bytes);for(unsigned p=d.tx.offset/4096;p<=(d.tx.offset+d.tx.bytes-1)/4096;++p)busy[p]=false;tx(d);++n;}return n;}
 template<class F> void spans(const Receive& r,F&& f)const{for(auto& h:held)if(h.event.event.id==r.event.id){f(h.bytes.data(),unsigned(h.bytes.size()),0u,0u);return;}throw std::runtime_error("mock lease missing");}
 void consume(uint64_t id){for(auto& h:held)if(h.event.event.id==id){check(!h.consumed,"mock double consume");h.consumed=true;return;}throw std::runtime_error("mock consume missing");}
 template<class F> unsigned release_ready(F&& f){unsigned n=0;while(!held.empty()&&held.front().consumed){auto r=held.front().event;owned-=r.event.nframes;held.pop_front();++n;f(r);}return n;}
 unsigned release_ready(){return release_ready([](const auto&){});}
 bool empty()const{return pending.empty()&&dones.empty()&&incoming.empty()&&held.empty();}
};
using Channel=usb4::UnifiedChannel<Mock>;
struct Pair {
 std::array<Mock,4> a,b;std::vector<unsigned char> sa=std::vector<unsigned char>(Channel::window),sb=std::vector<unsigned char>(Channel::window);std::unique_ptr<Channel> ca,cb;
 Pair(unsigned cap=262144,uint64_t hold=250000,usb4::ChannelLayout layout=usb4::ChannelLayout::shared_priority,unsigned cable=0){for(unsigned i=0;i<4;++i){a[i].map.rx_offset=b[i].map.rx_offset=i*Channel::window;a[i].peer=&b[i];b[i].peer=&a[i];a[i].source=&sa;b[i].source=&sb;}
  ca=std::make_unique<Channel>(std::array<Mock*,4>{&a[0],&a[1],&a[2],&a[3]},usb4::ChannelConfig{0,cap,hold,64,layout,cable});cb=std::make_unique<Channel>(std::array<Mock*,4>{&b[0],&b[1],&b[2],&b[3]},usb4::ChannelConfig{1,cap,hold,64,layout,cable});for(unsigned f=0;f<8;++f){ca->configure_flow(f,f<4?usb4::ChannelPriority::urgent:usb4::ChannelPriority::bulk);cb->configure_flow(f,f<4?usb4::ChannelPriority::urgent:usb4::ChannelPriority::bulk);}}
 unsigned send(unsigned flow,unsigned offset,unsigned bytes,usb4::ChannelMode mode){unsigned id=ca->reserve(flow,offset,bytes,mode);check(id,"source reserve");for(unsigned i=0;i<bytes;++i)sa[offset+i]=value(id,flow,i);ca->ready(id);return id;}
 void step(){ca->dispatch_one();cb->dispatch_one();for(unsigned i=0;i<4;++i){a[i].pump();b[i].pump();}ca->progress();cb->progress();}
 unsigned validate(usb4::ChannelReceive r){unsigned count=0;cb->spans(r.id,[&](const unsigned char* p,unsigned n,unsigned o){for(unsigned i=0;i<n;++i)check(p[i]==value(r.id,r.flow,o+i),"exact logical scatter bytes");count+=n;});check(count==r.bytes,"exact coverage");return count;}
 void drain_apps(){for(unsigned stepno=0;stepno<200000;++stepno){step();Channel::Completion c;while(ca->poll_complete(c)){}while(cb->poll_complete(c)){}usb4::ChannelReceive r;while(cb->poll_receive(r)){validate(r);cb->release(r.id);}while(ca->poll_receive(r))ca->release(r.id);if(ca->application_empty()&&cb->application_empty())return;}throw std::runtime_error("mock application deadlock");}
 void drain(){drain_apps();ca->begin_drain();cb->begin_drain();for(unsigned i=0;i<10000;++i){step();if(ca->empty()&&cb->empty())return;}throw std::runtime_error("mock token drain deadlock");}
};
static void test_layouts(){
    using Layout=usb4::ChannelLayout;
    using Mode=usb4::ChannelMode;
    for(auto layout:{Layout::bulk,Layout::shared_priority,Layout::split}){
        for(unsigned cable=0;cable<(layout==Layout::split?2u:1u);++cable){
            Pair pair(131072,250000,layout,cable);
            auto send=[&](unsigned flow,unsigned offset,unsigned bytes){
                auto id=pair.ca->reserve(flow,offset,bytes);
                check(id,"layout source reservation");
                for(unsigned i=0;i<bytes;++i)pair.sa[offset+i]=value(id,flow,i);
                pair.ca->ready(id);
            };
            if(layout==Layout::bulk){
                rejects([&]{pair.ca->reserve(0,0,4096);});
                rejects([&]{pair.ca->reserve(4,0,4096,Mode::whole1);});
            }else{
                if(layout==Layout::split){
                    rejects([&]{pair.ca->reserve(0,0,4096,Mode::striped);});
                    rejects([&]{pair.ca->reserve(4,0,4096,Mode(cable));});
                    for(unsigned q=2*cable;q<2*cable+2;++q)pair.a[q].blocked=true;
                }
                send(0,0,10240);
            }
            send(4,65536,1048576);
            if(layout==Layout::split){
                for(unsigned i=0;i<300;++i)pair.step();
                auto& bulk=pair.ca->bulk_TX_bytes;
                check(bulk[2*(1-cable)]+bulk[2*(1-cable)+1]==1048576,"blocked urgent cable cannot stop bulk");
                for(auto& path:pair.a)path.blocked=false;
            }
            pair.drain_apps();
            send(4,65536,1);
            pair.drain();
            auto& bulk=pair.ca->bulk_TX_bytes;
            auto& urgent=pair.ca->urgent_TX_bytes;
            for(unsigned q=0;q<4;++q){
                check((bulk[q]>0)==(layout!=Layout::split || q/2!=cable),"bulk ring participation");
                if(layout==Layout::split && q/2!=cable)check(!urgent[q],"bulk cable carries no urgent payload");
            }
            unsigned total=0;for(auto bytes:urgent)total+=bytes;
            check(total==(layout==Layout::bulk?0u:10240u),"urgent byte count");
        }
    }
}
static void test_bulk_tuning(){
 using Mode=usb4::ChannelMode;
 {Pair p(131072,1000000000);
 rejects([&]{p.ca->set_bulk_tuning(16384,131072);});
 rejects([&]{p.ca->set_bulk_tuning(131072,65536);});
 rejects([&]{p.ca->set_bulk_tuning(65536,98304);});
 rejects([&]{p.ca->set_bulk_tuning(65536,2097152);});}
 for(unsigned chunk:{32768u,65536u,131072u,262144u}){
  Pair p(131072,1000000000);
  // Only change the sender. RX must reconstruct even a pre-ANN fragment
  // from its wire geometry, independent of the local TX settings.
  p.ca->set_bulk_tuning(chunk,chunk);
  auto id=p.send(4,13,Channel::max_message,Mode::striped);
  rejects([&]{p.ca->set_bulk_window(1048576);});
  for(unsigned i=0;i<100;++i)p.ca->dispatch_one();
  for(auto& q:p.a){unsigned bytes=0;for(auto& x:q.pending)if(((x.flow>>36)&15)==0)bytes+=x.bytes;
    check(bytes==chunk,"each ring stops at configured bulk window");}
  auto urgent=p.send(0,Channel::max_message+4096,8192,Mode::whole0);
  bool published=false,paused=false;
  for(unsigned i=0;i<10000&&!published;++i){
    p.ca->dispatch_one();
    check(p.ca->last_submitted_id!=id,"new bulk before admitted urgent");
    published=p.ca->last_submitted_id==urgent && p.ca->last_submitted_bytes==8192;
    if(!published){for(unsigned q=0;q<4;++q)p.a[q].pump();p.ca->progress();p.cb->progress();}
  }
  check(published,"urgent published at next chunk boundary");
  for(unsigned i=0;i<10;++i){p.ca->dispatch_one();paused|=p.ca->last_submitted_id==id;}
  check(!paused,"bulk paused until urgent DMA completion");p.drain_apps();
  p.send(4,13,Channel::max_message-1,Mode::whole1);p.drain();
  rejects([&]{p.ca->set_bulk_tuning(65536,131072);});
 }
 // A tiny payload could otherwise validate with two different chunk sizes.
 Pair bad(131072,1000000000);bad.send(4,0,4096,Mode::whole0);
 for(unsigned i=0;i<10;++i)bad.ca->dispatch_one();
 auto& path=bad.a[1];while(path.pump()){}
 auto& events=bad.b[1].incoming;
 check(events.size()>=2,"announcement and data");events.back().header.flow^=htole64(4ull<<32);
 rejects([&]{bad.cb->progress();});check(bad.cb->failed(),"geometry mismatch poisons channel");
}
static void test_topology_fifo(){
 using Layout=usb4::ChannelLayout;
 using Mode=usb4::ChannelMode;
 Pair p(131072,1000000000);
 auto& ch=*p.ca;
 auto publish=[&](unsigned id,unsigned flow,unsigned off,unsigned bytes){
  check(id,"topology reservation");for(unsigned i=0;i<bytes;++i)p.sa[off+i]=value(id,flow,i);ch.ready(id);
 };
 rejects([&]{ch.reserve(0,0,4096,Layout::bulk);});
 rejects([&]{ch.reserve(4,0,4096,Layout(99));});
 // Reserve the future bulk owner first but publish the split owner first.
 auto bulk=ch.reserve(4,65536,131072,Layout::bulk);
 auto split=ch.reserve(0,0,4096,Layout::split);
 publish(split,0,0,4096);
 auto companion=ch.reserve(5,262144,131072);
 publish(companion,5,262144,131072);
 publish(bulk,4,65536,131072);
 auto late=ch.reserve(1,4096,4096,Layout::split);
 publish(late,1,4096,4096);
 // ID 2 starts on pair 0; withhold its local completion even after RX.
 p.a[0].delay_done=true;
 for(unsigned i=0;i<100;++i)p.step();
 check(ch.urgent_TX_bytes[0]==4096 && ch.urgent_TX_bytes[1]==0,"ready order chose split before bulk");
 check(ch.bulk_TX_bytes[0]+ch.bulk_TX_bytes[1]==0 && ch.bulk_TX_bytes[2]+ch.bulk_TX_bytes[3]==131072,"unspecified companion inherited split");
 check(!ch.source_free(0,4096)&&ch.source_free(262144,131072),"only companion completed");
 // Freeze a bulk path before opening the FIFO. No caller completion polls.
 p.a[0].delay_done=false;p.a[3].delay_done=true;
 for(unsigned i=0;i<100;++i)p.step();
 check(ch.bulk_TX_bytes[0]+ch.bulk_TX_bytes[1]==65536 && !ch.source_free(65536,131072),"bulk owner striped, still in DMA");
 check(ch.urgent_TX_bytes[0]+ch.urgent_TX_bytes[1]==4096,"later split cannot barge past bulk");
 p.a[3].delay_done=false;p.drain_apps();
 check(ch.urgent_TX_bytes[0]+ch.urgent_TX_bytes[1]==8192,"waiting urgent completed");
 auto prev=ch.bulk_TX_bytes;publish(ch.reserve(6,65536,131072),6,65536,131072);p.drain_apps();
 check(ch.bulk_TX_bytes[0]+ch.bulk_TX_bytes[1]-prev[0]-prev[1]==65536,"no request falls back to shared");
 // Cancel the blocked FIFO head: later compatible work may join immediately.
 auto owner=ch.reserve(0,0,4096,Layout::split);publish(owner,0,0,4096);
 for(auto& q:p.a)q.delay_done=true;
 auto first=ch.reserve(4,65536,4096,Layout::bulk);publish(first,4,65536,4096);
 auto same=ch.reserve(7,8192,4096,Layout::split);publish(same,7,8192,4096);
 check(ch.cancel(first)==usb4::ChannelCancel::cancelled,"cancel topology waiter");
 prev=ch.bulk_TX_bytes;
 for(unsigned i=0;i<100;++i)p.step();
 check(ch.bulk_TX_bytes[2]+ch.bulk_TX_bytes[3]-prev[2]-prev[3]==4096,"cancel unblocks compatible FIFO prefix");
 for(auto& q:p.a)q.delay_done=false;
 p.drain_apps();
 // Incompatible unrequested urgent and explicit routes wait, never reclassify or reroute.
 auto strict=ch.reserve(4,0,65536,Layout::bulk);publish(strict,4,0,65536);
 auto urgent=ch.reserve(0,65536,4096);publish(urgent,0,65536,4096);
 auto pinned=ch.reserve(5,131072,4096,Mode::whole1);publish(pinned,5,131072,4096);
 prev=ch.bulk_TX_bytes;auto before_urgent=ch.urgent_TX_bytes;
 for(auto& q:p.a)q.delay_done=true;
 for(unsigned i=0;i<100;++i)p.step();
 check(ch.urgent_TX_bytes==before_urgent,"no urgent admission in bulk-only");
 for(auto& q:p.a)q.delay_done=false;
 p.drain();
 check(ch.bulk_TX_bytes[2]+ch.bulk_TX_bytes[3]-prev[2]-prev[3]==32768+4096,"fixed cable honored after handoff");
}
int main(){
 test_layouts();
 test_topology_fifo();
 test_bulk_tuning();
 using Mode=usb4::ChannelMode;
 {Pair p;rejects([&]{p.ca->configure_flow(9,usb4::ChannelPriority(3));});rejects([&]{p.ca->reserve(0,0,4096,Mode(5));});rejects([&]{p.ca->reserve(0,Channel::control_begin,1,Mode::whole0);});
  auto id=p.ca->reserve(0,17,4096,Mode::striped);check(id,"reserve");check(p.ca->cancel(id)==usb4::ChannelCancel::in_flight,"active producer cancellation refused");check(!p.ca->reserve(1,4096,1,Mode::whole1),"global page alias rejected");p.ca->ready(id);check(p.ca->cancel(id)==usb4::ChannelCancel::cancelled&&p.ca->source_free(17,4096),"queued cancellation");p.drain();rejects([&]{p.ca->reserve(0,0,1,Mode::whole0);});}
 {Pair p;auto id=p.send(0,17,65536,Mode::striped);for(unsigned i=0;i<1000;++i){p.ca->dispatch_one();if(p.ca->last_submitted_id==id)break;for(unsigned q=0;q<4;++q)p.a[q].pump();p.cb->progress();}p.a[1].hold_wire=true;for(unsigned i=0;i<100;++i)p.step();bool data_arrived=false;for(auto& h:p.b[3].held)if(((le64toh(h.event.header.flow)>>36)&15)==0)data_arrived=true;check(data_arrived,"other path fragments arrive before ANN");check(!p.ca->source_free(17,65536),"source retained across delayed ANN/data");check(p.ca->cancel(id)==usb4::ChannelCancel::in_flight,"accepted announcement is in flight");usb4::ChannelReceive r;check(!p.cb->poll_receive(r),"preannouncement partial unavailable");p.a[1].hold_wire=false;p.drain();check(p.ca->completed_messages==1&&p.cb->received_messages==1,"aggregate one shot");}
 {Pair p;p.send(4,0,Channel::max_message,Mode::whole0);p.drain_apps();p.send(5,0,Channel::max_message,Mode::whole1);p.drain_apps();p.send(4,0,Channel::max_message,Mode::striped);p.drain();for(auto& q:p.b)check(q.highwater<=994,"exact shared RX occupancy bound");}
 {Pair p;p.send(0,0,4096,Mode::whole0);p.send(0,4096,4096,Mode::whole1);p.a[1].delay_done=true;for(unsigned i=0;i<100;++i)p.step();check(p.ca->submitted_fragments<=1,"same flow waits previous local completion");for(auto& q:p.b)for(auto& h:q.held)if(((le64toh(h.event.header.flow)>>36)&15)<2)check(uint32_t(le64toh(h.event.header.sequence))==1,"later flow request not published");p.a[1].delay_done=false;p.drain();check(p.cb->received_messages==2,"perflow ordering across chosen paths");}
 // Hold a complete2MiB receive. Its residual reservation prevents a second same-route
 // message from partially occupying the remaining ring space. Releasing logically
 // is insufficient until FIFO repost; token update then permits whole admission.
 {Pair p;p.send(4,0,Channel::max_message,Mode::whole0);usb4::ChannelReceive held{};Channel::Completion c;for(unsigned i=0;i<20000&&!held.id;++i){p.step();while(p.ca->poll_complete(c)){}p.cb->poll_receive(held);}check(held.id,"first held whole message");p.validate(held);
  p.send(5,0,Channel::max_message,Mode::whole0);auto before=p.ca->submitted_fragments;for(unsigned i=0;i<10000;++i)p.step();check(p.ca->submitted_fragments==before&&p.ca->credit_waits,"no partial overadmission under held RX credit");p.cb->release(held.id);p.drain();check(p.cb->received_messages==2,"physical repost credit recovery");}
 // Per-ring publication windows, all four bulk paths and strict next-chunk priority.
 for(unsigned cap:{65536u,131072u,262144u}){Pair p(cap,1000000000);p.send(4,0,1048576,Mode::striped);p.send(5,1048576,1048576,Mode::striped);for(unsigned i=0;i<500;++i)p.ca->dispatch_one();for(unsigned q=0;q<4;++q){unsigned bytes=0;for(auto& x:p.a[q].pending)if(((x.flow>>36)&15)==0)bytes+=x.bytes;check(bytes==cap,"per ring bulk publication cap");}
  p.a[1].pump();p.ca->progress();p.cb->progress();p.send(0,2*1048576,4096,Mode::whole0);bool urgent=false;for(unsigned i=0;i<20&&!urgent;++i){p.ca->dispatch_one();urgent=p.ca->last_submitted_id==3;}check(urgent,"urgent selected at next chunk boundary");p.drain();for(auto max:p.ca->max_bulk_outstanding)check(max<=cap,"observed cap respected");}
 // One-way sustained source reuse requires reverse progress-only traffic. Peer
 // has no application sends; held consumers on one path do not stop other tokens.
 {Pair p;unsigned sent=0,received=0;for(unsigned k=0;k<300000;++k){Channel::Completion c;while(p.ca->poll_complete(c)){}if(sent<3000&&p.ca->source_free(0,4096)){p.send(sent%4,0,4096,sent%3?Mode::automatic:Mode::striped);++sent;}p.step();usb4::ChannelReceive r;while(p.cb->poll_receive(r)){p.validate(r);p.cb->release(r.id);++received;}if(sent==3000&&received==3000)break;}p.drain();check(sent==3000&&received==3000&&p.cb->token_sent>0,"one way credit progress and repeated reuse");}
 {Pair p;for(unsigned i=0;i<Channel::tx_capacity;++i)check(p.ca->reserve(i%4,i*4096,1,Mode::whole0),"bounded slots");check(!p.ca->reserve(0,Channel::tx_capacity*4096,1,Mode::whole0),"metadata backpressure");}
 {Pair p;p.send(0,0,65536,Mode::striped);p.a[1].throw_after_accept=true;bool threw=false;for(unsigned i=0;i<100&&!threw;++i)try{p.ca->dispatch_one();}catch(...){threw=true;}check(threw&&p.ca->failed()&&!p.ca->source_free(0,65536),"uncertain accepted ANN fails closed");}
 {Pair p;p.a[3].map.rx_offset=0;rejects([&]{Channel bad({&p.a[0],&p.a[1],&p.a[2],&p.a[3]});});}
 {Pair p;p.send(0,0,4096,Mode::whole0);for(unsigned i=0;i<100&&p.a[1].pending.empty();++i)p.ca->dispatch_one();p.a[1].pump();auto duplicate=p.b[1].incoming.front();p.b[1].incoming.push_back(duplicate);rejects([&]{p.cb->progress();});check(p.cb->failed()&&p.b[1].owned,"duplicate ANN quarantines leases");}
 std::cout<<"PASS shared rings: exact byte coverage, pre-ANN fragments, source lifetime,2MiB routes, flow FIFO, complete RX reservation, physical-credit recovery,64/128/256KiB caps, all4bulk paths, urgent selection,3000one-way reuse, token quiesce, cancellation and fault quarantine\n";
}
