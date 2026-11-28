#pragma once
#include "channel_mapping.hpp"
#include <array>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <endian.h>

namespace usb4 {
enum class ChannelPriority:uint8_t {urgent,bulk};
enum class ChannelMode:uint8_t {whole0,whole1,striped,automatic};
enum class ChannelLayout : uint8_t { bulk, shared_priority, split };
enum class ChannelCancel:uint8_t {cancelled,in_flight,unknown};
struct ChannelReceive {uint32_t id{},flow{},sequence{},bytes{};};
struct ChannelConfig {unsigned rank=0,bulk_window=131072;uint64_t token_hold_ns=250000;unsigned token_coalesce_frames=64;
    ChannelLayout layout=ChannelLayout::shared_priority;
    unsigned urgent_cable=0;
    unsigned bulk_chunk_bytes=65536;
};
// One exclusive owner. Paths: cable0 pair0/pair1, cable1 pair0/pair1.
// All paths carry both priorities. Session, rank and flow configuration must match.
template<class Path> class UnifiedChannel {
public:
    static constexpr uint32_t window=4*1024*1024,max_message=2*1024*1024,chunk_bytes=65536,control_begin=window-4*4096;
    static constexpr unsigned tx_capacity=64,flow_capacity=32,max_fragments=64,rx_capacity=2064,hash_capacity=8192;
    static constexpr uint64_t wire_tag=0x5544020000000000ull,wire_mask=0xffffff0000000000ull;
    struct Completion {uint32_t id{},flow{},bytes{};};
private:
    enum class State:uint8_t {free,producing,waiting,ready,sending,submitted,done};
    enum Kind:unsigned {data=0,announce=1,token=2};
    enum Flag:unsigned {draining=1,stop=2,stop_ack=4};
    struct Fragment {uint32_t offset{},bytes{};uint8_t path{};bool done{};};
    struct Tx {State state{};uint32_t id{},flow{},offset{},bytes{},sequence{};ChannelMode mode{},resolved{};std::optional<ChannelLayout> request;bool fixed_route{};uint64_t ready_order{};unsigned count{},next{},completed{};bool announced{},announce_done{};std::array<unsigned,4> footprint{};std::array<Fragment,max_fragments> fragments{};};
    struct RxFragment {unsigned path{};typename Path::Receive rx{};uint32_t offset{};};
    struct Rx {bool used{},announced{},complete{},delivered{};ChannelReceive message{};uint32_t base{};ChannelMode mode{};unsigned chunk{};uint64_t seen{};unsigned covered{},count{},planned{};int next=-1;std::array<unsigned,4> footprint{};std::array<Fragment,max_fragments> plan{};std::array<RxFragment,max_fragments> fragments{};};
    struct Flow {bool configured{};ChannelPriority priority{};uint32_t tx_sequence{};uint64_t rx_sequence=1;int rx_head=-1;};
    struct Token {bool owned{},tx_live{},peer_drain{},received_stop{},received_ack{},quiesced{};unsigned tx_flags{};uint32_t next_round{},expected_round{};uint64_t pending_lease{},owned_since{},received_at{};std::array<uint64_t,2> last_sent{};};
    std::array<Path*,4> paths_;ChannelConfig config_;
    std::array<Tx,tx_capacity> tx_{};std::array<Flow,flow_capacity> flows_{};
    std::array<uint32_t,window/4096> owners_{};std::array<int,2> active_{{-1,-1}};
    std::unique_ptr<std::array<Rx,rx_capacity>> rx_{new std::array<Rx,rx_capacity>};
    std::array<int,hash_capacity> hash_{};std::array<unsigned,rx_capacity> free_{};unsigned free_count_=rx_capacity;
    // reserved_ includes unpublished fragments; accepted_ does not. Credit never exceeds accepted_.
    std::array<std::array<uint64_t,2>,4> reserved_{},accepted_{},returned_{},rx_reserved_{},reposted_{};
    std::array<uint64_t,4> bulk_outstanding_{};std::array<Token,4> tokens_{};
    uint32_t next_id_{};uint64_t ready_order_{};std::array<unsigned,2> auto_cable_{};
    unsigned reap_cursor_{},delivery_cursor_{},token_cursor_{};bool failed_{},sealed_{};
    static void need(bool b,const char* s){if(!b)throw std::runtime_error(s);}
    static uint64_t now(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
    void healthy()const{need(!failed_,"unified channel failed; retain DMA ownership");}
    static unsigned budget(unsigned p){return p==0?480:512;}
    static unsigned frames(uint32_t offset,uint32_t bytes){return 1+(offset%4096+bytes+4095)/4096;}
    static bool overlap(uint64_t a,uint64_t n,uint64_t b,uint64_t m){return a<b+m&&b<a+n;}
    static uint64_t wire(Kind k,unsigned extra,uint32_t low){return wire_tag|(uint64_t(k)<<36)|(uint64_t(extra)<<32)|low;}
    static unsigned kind(uint64_t w){return (w>>36)&15;}
    static unsigned extra(uint64_t w){return (w>>32)&15;}
    unsigned priority(const Tx& x)const{return unsigned(flows_[x.flow].priority);}
    ChannelMode default_route(ChannelLayout layout,ChannelPriority priority,uint32_t bytes)const{
        if(layout==ChannelLayout::split){
            unsigned cable=priority==ChannelPriority::urgent ? config_.urgent_cable : 1-config_.urgent_cable;
            return cable==0 ? ChannelMode::whole0 : ChannelMode::whole1;
        }
        if(priority==ChannelPriority::urgent || bytes==1)return ChannelMode::automatic;
        return ChannelMode::striped;
    }
    bool allowed_route(ChannelLayout layout,ChannelPriority priority,uint32_t bytes,ChannelMode route)const{
        if(layout==ChannelLayout::shared_priority)return true;
        if(layout==ChannelLayout::bulk){
            if(priority!=ChannelPriority::bulk)return false;
            if(bytes==1)return route!=ChannelMode::striped;
        }
        return route==default_route(layout,priority,bytes);
    }
    // FIFO is for conflicting TX topologies; ready members still use the
    // ordinary priority, flow ordering, credits and DMA completion machinery.
    ChannelLayout tx_layout_=ChannelLayout::shared_priority;
    unsigned members_=0,requesters_=0,waiting_count_=0;
    std::array<unsigned,tx_capacity> waiting_{};
    bool supports(const Tx& x,ChannelLayout layout)const{
        auto p=flows_[x.flow].priority;
        return allowed_route(layout,p,x.bytes,x.fixed_route?x.mode:default_route(layout,p,x.bytes));
    }
    bool join(Tx& x){
        auto layout=x.request.value_or(config_.layout);
        if(!x.request && requesters_ && supports(x,tx_layout_))layout=tx_layout_;
        if(members_ && layout!=tx_layout_)return false;
        tx_layout_=layout;
        if(!x.fixed_route)x.mode=default_route(layout,flows_[x.flow].priority,x.bytes);
        x.state=State::ready;++members_;requesters_+=x.request.has_value();return true;
    }
    void advance_waiters(){
        unsigned n=0;
        while(n<waiting_count_ && join(tx_[waiting_[n]]))++n;
        if(n){std::move(waiting_.begin()+n,waiting_.begin()+waiting_count_,waiting_.begin());waiting_count_-=n;}
    }
    void leave_topology(Tx& x){
        if(x.state==State::waiting){
            auto end=waiting_.begin()+waiting_count_;
            auto it=std::find(waiting_.begin(),end,unsigned(&x-tx_.data()));
            need(it!=end,"missing topology waiter");std::move(it+1,end,it);--waiting_count_;
        }else{--members_;requesters_-=x.request.has_value();}
        if(waiting_count_)advance_waiters();
    }
    Tx* find_tx(uint32_t id){for(auto& x:tx_)if(x.state!=State::free&&x.id==id)return &x;return nullptr;}
    static unsigned key(uint32_t id){return (uint64_t(id)*11400714819323198485ull)>>(64-13);}
    unsigned hash_slot(uint32_t id)const{unsigned p=key(id);for(unsigned n=0;n<hash_capacity;++n,p=(p+1)%hash_capacity){int i=hash_[p];if(i<0||(*rx_)[i].message.id==id)return p;}throw std::runtime_error("bounded RX hash capacity");}
    void erase_hash(uint32_t id){unsigned hole=hash_slot(id);need(hash_[hole]>=0,"RX hash release");unsigned p=(hole+1)%hash_capacity;while(hash_[p]>=0){unsigned home=key((*rx_)[hash_[p]].message.id);if((p+hash_capacity-home)%hash_capacity>=(p+hash_capacity-hole)%hash_capacity){hash_[hole]=hash_[p];hole=p;}p=(p+1)%hash_capacity;}hash_[hole]=-1;}
    void release_source(Tx& x){for(unsigned p=x.offset/4096;p<=(x.offset+x.bytes-1)/4096;++p){need(owners_[p]==x.id,"shared source ownership");owners_[p]=0;}}
    void append(Tx& x,unsigned path,uint32_t offset,uint32_t bytes){need(x.count<max_fragments,"logical fragment bound");x.fragments[x.count++]={offset,bytes,uint8_t(path),false};}
    // The default geometry keeps its original wire encoding. Nondefault sizes
    // travel with every fragment: RX may see payload before the announcement.
    static unsigned chunk_code(unsigned bytes){
        switch(bytes){case 65536:return 0;case 32768:return 1;case 131072:return 2;case 262144:return 3;}
        throw std::runtime_error("bulk chunk must be 32, 64, 128 or 256 KiB");
    }
    static unsigned decode_chunk(unsigned bits){
        constexpr unsigned sizes[]={65536,32768,131072,262144};return sizes[bits>>2];
    }
    static void validate_bulk(unsigned chunk,unsigned cap){
        chunk_code(chunk);
        need(cap>=chunk && cap<=1048576 && cap%chunk==0,"bulk window must be a chunk multiple up to 1 MiB");
    }
    unsigned tx_chunk(const Tx& x)const{return priority(x)==1?config_.bulk_chunk_bytes:chunk_bytes;}
    unsigned geometry(const Tx& x)const{return (chunk_code(tx_chunk(x))<<2)|unsigned(x.resolved);}
    void plan(Tx& x,ChannelMode resolved,unsigned chunk){
        need(unsigned(resolved)<3,"resolved route");x.resolved=resolved;x.count=x.next=x.completed=0;x.footprint={};unsigned pair=x.id&1;
        if(resolved==ChannelMode::striped){unsigned split=(x.bytes+1)/2,a=0,b=split,step=0;while(a<split||b<x.bytes){if(a<split){unsigned n=std::min(chunk,split-a);append(x,(pair+step)%2,a,n);a+=n;}if(b<x.bytes){unsigned n=std::min(chunk,x.bytes-b);append(x,2+(pair+step)%2,b,n);b+=n;}++step;}}
        else {unsigned offset=0,step=0,cable=unsigned(resolved);while(offset<x.bytes){unsigned n=std::min(chunk,x.bytes-offset);append(x,2*cable+(pair+step)%2,offset,n);offset+=n;++step;}}
        for(unsigned i=0;i<x.count;++i){auto& f=x.fragments[i];x.footprint[f.path]+=frames(x.offset+f.offset,f.bytes);}x.footprint[x.fragments[0].path]+=2;for(auto n:x.footprint)need(n<=budget(priority(x)),"message exceeds priority receive reservation");
    }
    bool earlier_flow(const Tx& x)const{for(auto& y:tx_)if(y.flow==x.flow&&y.state>=State::ready&&y.state<State::done&&y.ready_order<x.ready_order)return true;return false;}
    bool has_credit(const Tx& x)const{unsigned p=priority(x);for(unsigned q=0;q<4;++q)if(reserved_[q][p]-returned_[q][p]+x.footprint[q]>budget(p))return false;return true;}
    bool choose(unsigned p){Tx* chosen=nullptr;unsigned index=0;for(unsigned i=0;i<tx_capacity;++i){auto& x=tx_[i];if(x.state!=State::ready||priority(x)!=p||earlier_flow(x)||(chosen&&chosen->ready_order<x.ready_order))continue;ChannelMode resolved=x.mode==ChannelMode::automatic?ChannelMode(auto_cable_[p]):x.mode;plan(x,resolved,tx_chunk(x));if(!has_credit(x)&&x.mode==ChannelMode::automatic){resolved=ChannelMode(unsigned(resolved)^1);plan(x,resolved,tx_chunk(x));}if(!has_credit(x)){++credit_waits;continue;}chosen=&x;index=i;}
        if(!chosen)return false;for(unsigned q=0;q<4;++q)reserved_[q][p]+=chosen->footprint[q];chosen->state=State::sending;active_[p]=int(index);return true;
    }
    void tx_done(unsigned path,const typename Path::Done& e){
        if(e.ticket>>63){auto& t=tokens_[path];need(t.tx_live&&e.ticket==((1ull<<63)|uint64_t(t.next_round-2))&&e.tx.offset==control_begin+path*4096&&e.tx.bytes==1,"token TX identity");t.tx_live=false;if(t.tx_flags&stop_ack)t.quiesced=true;return;}
        unsigned i=unsigned(e.ticket&255),f=unsigned((e.ticket>>8)&255);uint32_t id=uint32_t(e.ticket>>16);need(i<tx_capacity,"aggregate completion ticket");auto& x=tx_[i];need(x.id==id&&x.state>=State::sending&&x.state<State::done,"aggregate completion identity");
        if(f==255){need(x.announced&&!x.announce_done&&path==x.fragments[0].path&&e.tx.bytes==1&&e.tx.offset==control_begin+path*4096,"announcement completion");x.announce_done=true;}
        else {need(f<x.count&&f<x.next,"fragment completion index");auto& fragment=x.fragments[f];need(fragment.path==path&&!fragment.done&&e.tx.bytes==fragment.bytes&&e.tx.offset==x.offset+fragment.offset,"aggregate completion range");fragment.done=true;++x.completed;if(priority(x)==1){need(bulk_outstanding_[path]>=fragment.bytes,"bulk published accounting");bulk_outstanding_[path]-=fragment.bytes;}}
        if(x.announce_done&&x.completed==x.count){need(x.next==x.count,"completion before publication");release_source(x);leave_topology(x);x.state=State::done;}
    }
    Rx& assembly(uint32_t id,uint32_t flow,uint32_t order,uint32_t total,uint32_t base,ChannelMode mode,unsigned chunk){
        need(id&&flow<flow_capacity&&flows_[flow].configured&&order&&order>=flows_[flow].rx_sequence,"logical flow identity/order");need(total&&total<=max_message&&base<control_begin&&total<=control_begin-base&&unsigned(mode)<3,"logical source extent/route");
        need(flows_[flow].priority==ChannelPriority::bulk || chunk==chunk_bytes,"invalid urgent geometry");
        unsigned slot=hash_slot(id);int index=hash_[slot];if(index<0){
            need(allowed_route(config_.layout,flows_[flow].priority,total,mode),"incoming route conflicts with channel layout");need(!sealed_&&free_count_,"late announcement or RX assembly bound");index=int(free_[--free_count_]);auto& r=(*rx_)[index];r=Rx{};r.used=true;r.message={id,flow,order,total};r.base=base;r.mode=mode;r.chunk=chunk;hash_[slot]=index;
            Tx shape{};shape.id=id;shape.flow=flow;shape.offset=base;shape.bytes=total;plan(shape,mode,chunk);r.planned=shape.count;r.plan=shape.fragments;r.footprint=shape.footprint;
            // First observation reserves the complete reconstructed plan, even
            // when cross-path data arrives before ANN. ANN must not charge twice.
            unsigned p=unsigned(flows_[flow].priority);for(unsigned q=0;q<4;++q)need(rx_reserved_[q][p]+r.footprint[q]<=budget(p),"peer exceeds reserved receive bank");for(unsigned q=0;q<4;++q)rx_reserved_[q][p]+=r.footprint[q];
            int* link=&flows_[flow].rx_head;while(*link>=0&&(*rx_)[*link].message.sequence<order)link=&(*rx_)[*link].next;need(*link<0||(*rx_)[*link].message.sequence!=order,"duplicate logical flow sequence");r.next=*link;*link=index;}
        auto& r=(*rx_)[index];need(r.used&&!r.delivered&&r.message.flow==flow&&r.message.sequence==order&&r.message.bytes==total&&r.base==base&&r.mode==mode&&r.chunk==chunk,"logical identity/plan changed");return r;
    }
    void receive(unsigned path,const typename Path::Receive& event){
        auto& h=event.header;uint64_t w=le64toh(h.flow),sequence=le64toh(h.sequence),extent=le64toh(h.logical_offset);need((w&wire_mask)==wire_tag,"channel wire version");unsigned k=kind(w),mode=extra(w);
        if(k==token){auto& t=tokens_[path];unsigned flags=mode;need(flags==0||flags==draining||flags==(draining|stop)||flags==(draining|stop_ack),"token flags");need(!t.owned&&!t.pending_lease&&!t.quiesced&&uint32_t(w)==t.expected_round&&event.event.bytes==1&&event.event.nframes==2&&le64toh(h.source_offset)==control_begin+path*4096,"token receive identity/authority");
            need(!(flags&stop)||config_.rank==1,"STOP role");need(!(flags&stop_ack)||config_.rank==0,"ACK role");need(!(flags&(stop|stop_ack))||sealed_,"STOP before sealed application drain");
            need(!t.received_stop&&!t.received_ack,"token after terminal receive");
            if(config_.rank==0)need(bool(flags&stop_ack)==bool(t.tx_flags&stop),"ACK requires prior STOP; STOP requires terminal ACK");
            std::array<uint64_t,2> update{{extent,sequence}};for(unsigned p=0;p<2;++p){need(update[p]>=returned_[path][p]&&update[p]<=accepted_[path][p],"credit exceeds actually published frames");returned_[path][p]=update[p];}
            need(t.expected_round<=UINT32_MAX-2,"token round exhausted");t.expected_round+=2;t.pending_lease=event.event.id;t.received_at=now();t.peer_drain|=flags&draining;t.received_stop=flags&stop;t.received_ack=flags&stop_ack;paths_[path]->consume(event.event.id);++token_received;return;}
        need(k==data||k==announce,"channel packet kind");uint32_t flow=uint32_t(w),id=uint32_t(sequence),order=uint32_t(sequence>>32),total=uint32_t(extent>>32),low=uint32_t(extent);uint64_t source=le64toh(h.source_offset);uint32_t base=low;if(k==data){need(source>=low&&source-low<=UINT32_MAX,"fragment source base");base=uint32_t(source-low);}
        auto& r=assembly(id,flow,order,total,base,ChannelMode(mode&3),decode_chunk(mode));
        if(k==announce){need(!r.announced&&event.event.bytes==1&&event.event.nframes==2&&path==r.plan[0].path&&source==control_begin+path*4096,"announcement identity/geometry");r.announced=true;paths_[path]->consume(event.event.id);++announcements_received;}
        else {unsigned f=0;while(f<r.planned&&r.plan[f].offset!=low)++f;need(f<r.planned&&!(r.seen&(1ull<<f))&&r.plan[f].path==path&&r.plan[f].bytes==event.event.bytes&&event.event.nframes==frames(base+low,event.event.bytes),"fragment differs from announced plan/duplicate");need(r.count<max_fragments,"RX fragment count");r.seen|=1ull<<f;r.fragments[r.count++]={path,event,low};r.covered+=event.event.bytes;need(r.covered<=total,"logical coverage overflow");}
        r.complete=r.announced&&r.covered==total&&r.count==r.planned;
    }
    void reposted(unsigned path,const typename Path::Receive& r){uint64_t w=le64toh(r.header.flow);unsigned k=kind(w);if(k==token){auto& t=tokens_[path];need(t.pending_lease==r.event.id&&!t.owned,"token repost identity");max_token_repost_wait_ns[path]=std::max(max_token_repost_wait_ns[path],now()-t.received_at);t.pending_lease=0;if(t.received_ack){t.quiesced=true;return;}t.owned=true;t.owned_since=now();return;}
        need(k==data||k==announce,"repost classification");unsigned flow=uint32_t(w);need(flow<flow_capacity&&flows_[flow].configured,"repost flow");unsigned p=unsigned(flows_[flow].priority);need(rx_reserved_[path][p]>=r.event.nframes,"repost before reservation/duplicate credit");rx_reserved_[path][p]-=r.event.nframes;need(reposted_[path][p]<=UINT64_MAX-r.event.nframes,"credit counter exhausted");reposted_[path][p]+=r.event.nframes;}
    unsigned release_ready(unsigned path){return paths_[path]->release_ready([&](const auto& r){reposted(path,r);});}
    bool dispatch_token(){uint64_t at=now();for(unsigned k=0;k<4;++k){unsigned q=(token_cursor_+k)%4;auto& t=tokens_[q];if(!t.owned||t.tx_live||t.quiesced)continue;uint64_t delta=(reposted_[q][0]-t.last_sent[0])+(reposted_[q][1]-t.last_sent[1]);if(!sealed_&&delta<config_.token_coalesce_frames&&at-t.owned_since<config_.token_hold_ns)continue;if(!paths_[q]->can_submit(control_begin+q*4096,1))continue;
            unsigned flags=sealed_?unsigned(draining):0u;if(config_.rank==0&&sealed_&&t.peer_drain)flags|=stop;if(config_.rank==1&&t.received_stop)flags|=stop_ack;need(t.next_round<=UINT32_MAX-2,"token round exhausted");uint32_t round=t.next_round;
            paths_[q]->submit(control_begin+q*4096,1,wire(token,flags,round),reposted_[q][1],reposted_[q][0],(1ull<<63)|round);t.next_round+=2;t.tx_live=true;t.tx_flags=flags;t.owned=false;t.last_sent=reposted_[q];++token_sent;token_cursor_=(q+1)%4;last_submitted_id=0;return true;}return false;
    }
public:
    uint64_t submitted_fragments{},completed_messages{},received_messages{},released_messages{},backpressure{},credit_waits{},token_sent{},token_received{},announcements_received{};
    uint32_t last_submitted_id{},last_submitted_path{},last_submitted_bytes{};std::array<uint64_t,4> max_bulk_outstanding{},max_token_repost_wait_ns{},bulk_TX_bytes{},urgent_TX_bytes{};
    explicit UnifiedChannel(std::array<Path*,4> paths,ChannelConfig config={}):paths_(paths),config_(config){validate_bulk(config.bulk_chunk_bytes,config.bulk_window);need(config.rank<2&&config.token_hold_ns>0&&config.token_coalesce_frames>0,"channel configuration");need(config.urgent_cable<2 && unsigned(config.layout)<=unsigned(ChannelLayout::split),"channel layout configuration");hash_.fill(-1);for(unsigned i=0;i<rx_capacity;++i)free_[i]=i;
        for(unsigned i=0;i<4;++i){need(paths_[i]&&paths_[i]->empty(),"channel requires empty exclusive paths");const auto& a=paths_[i]->mapping();const auto& first=paths_[0]->mapping();need(a.registered&&a.bytes==window&&a.tx==first.tx&&a.tx_offset==first.tx_offset,"shared persistent TX window");for(unsigned j=0;j<4;++j){need(paths_[j],"channel path missing");const auto& b=paths_[j]->mapping();need(!(a.tx==b.rx),"cross-path TX/RX alias");if(i!=j&&a.rx==b.rx)need(!overlap(a.rx_offset,a.bytes,b.rx_offset,b.bytes),"overlapping RX windows");}
            tokens_[i].owned=config.rank==0;tokens_[i].next_round=config.rank?2:1;tokens_[i].expected_round=config.rank?1:2;tokens_[i].owned_since=now();owners_[control_begin/4096+i]=UINT32_MAX;}
    }
    void configure_flow(uint32_t f,ChannelPriority p){healthy();need(!sealed_&&f<flow_capacity&&!flows_[f].configured&&unsigned(p)<2,"flow configuration");flows_[f].configured=true;flows_[f].priority=p;}
    uint32_t reserve(uint32_t flow,uint32_t offset,uint32_t bytes){
        return reserve_impl(flow,offset,bytes,std::nullopt,std::nullopt);
    }
    uint32_t reserve(uint32_t flow,uint32_t offset,uint32_t bytes,ChannelLayout topology){
        return reserve_impl(flow,offset,bytes,topology,std::nullopt);
    }
    uint32_t reserve(uint32_t flow,uint32_t offset,uint32_t bytes,ChannelMode route){
        return reserve_impl(flow,offset,bytes,std::nullopt,route);
    }
private:
    uint32_t reserve_impl(uint32_t flow,uint32_t offset,uint32_t bytes,std::optional<ChannelLayout> topology,std::optional<ChannelMode> route){
        healthy();need(!sealed_&&flow<flow_capacity&&flows_[flow].configured&&bytes&&bytes<=max_message&&offset<control_begin&&bytes<=control_begin-offset,"source reservation bounds/flow/drain");
        auto layout=topology.value_or(config_.layout);
        need(unsigned(layout)<=unsigned(ChannelLayout::split) && (layout==config_.layout || config_.layout==ChannelLayout::shared_priority),"topology outside session layout");
        auto pclass=flows_[flow].priority;auto mode=route.value_or(default_route(layout,pclass,bytes));
        need(unsigned(mode)<=3&&(mode!=ChannelMode::striped||bytes>=2),"channel mode");
        need(allowed_route(layout,pclass,bytes,mode),"reservation conflicts with channel layout");
        for(unsigned p=offset/4096;p<=(offset+bytes-1)/4096;++p)if(owners_[p]){++backpressure;return 0;}Tx* x=nullptr;for(auto& y:tx_)if(y.state==State::free){x=&y;break;}if(!x){++backpressure;return 0;}need(next_id_<UINT32_MAX-1,"channel ID exhausted");*x=Tx{};x->state=State::producing;x->id=++next_id_;x->flow=flow;x->offset=offset;x->bytes=bytes;x->mode=mode;x->request=topology;x->fixed_route=route.has_value();for(unsigned p=offset/4096;p<=(offset+bytes-1)/4096;++p)owners_[p]=x->id;return x->id;}
public:
    void ready(uint32_t id){healthy();auto* x=find_tx(id);need(!sealed_&&x&&x->state==State::producing,"producer readiness/drain");x->ready_order=++ready_order_;
        if(waiting_count_ || !join(*x)){
            need(waiting_count_<tx_capacity,"topology FIFO capacity");
            x->state=State::waiting;waiting_[waiting_count_++]=unsigned(x-tx_.data());
        }}
    ChannelCancel cancel(uint32_t id){healthy();auto* x=find_tx(id);if(!x)return ChannelCancel::unknown;if(x->state==State::producing||x->announced||x->state==State::done)return ChannelCancel::in_flight;if(x->state==State::sending)for(unsigned q=0;q<4;++q)reserved_[q][priority(*x)]-=x->footprint[q];for(auto& a:active_)if(a>=0&&&tx_[a]==x)a=-1;release_source(*x);leave_topology(*x);x->state=State::free;return ChannelCancel::cancelled;}
private:
    unsigned split_turn_=0;
    bool dispatch_payload(unsigned p){
        if(active_[p]<0 && !choose(p))return false;
        unsigned index=unsigned(active_[p]);auto& x=tx_[index];unsigned path=x.fragments[0].path;
        if(!x.announced){if(!paths_[path]->can_submit(control_begin+path*4096,1))return false;need(flows_[x.flow].tx_sequence!=UINT32_MAX,"flow sequence exhausted");x.sequence=++flows_[x.flow].tx_sequence;paths_[path]->submit(control_begin+path*4096,1,wire(announce,geometry(x),x.flow),(uint64_t(x.sequence)<<32)|x.id,(uint64_t(x.bytes)<<32)|x.offset,(uint64_t(x.id)<<16)|(255ull<<8)|index);accepted_[path][p]+=2;x.announced=true;last_submitted_id=x.id;last_submitted_path=path;last_submitted_bytes=0;return true;}
        auto& f=x.fragments[x.next];path=f.path;if(p==1&&bulk_outstanding_[path]+f.bytes>config_.bulk_window){++backpressure;return false;}if(!paths_[path]->can_submit(x.offset+f.offset,f.bytes)){++backpressure;return false;}
        paths_[path]->submit(x.offset+f.offset,f.bytes,wire(data,geometry(x),x.flow),(uint64_t(x.sequence)<<32)|x.id,(uint64_t(x.bytes)<<32)|f.offset,(uint64_t(x.id)<<16)|(uint64_t(x.next)<<8)|index);accepted_[path][p]+=frames(x.offset+f.offset,f.bytes);++x.next;++submitted_fragments;last_submitted_id=x.id;last_submitted_path=path;last_submitted_bytes=f.bytes;if(p==1){bulk_TX_bytes[path]+=f.bytes;bulk_outstanding_[path]+=f.bytes;max_bulk_outstanding[path]=std::max(max_bulk_outstanding[path],bulk_outstanding_[path]);}else urgent_TX_bytes[path]+=f.bytes;if(x.next==x.count){x.state=State::submitted;active_[p]=-1;if(x.mode==ChannelMode::automatic)auto_cable_[p]=unsigned(x.resolved)^1;}return true;
    }
public:
    bool dispatch_one(){
        healthy();
        try{
            last_submitted_id=0;
            if(dispatch_token())return true;
            if(sealed_)return false;
            if(tx_layout_==ChannelLayout::bulk)return dispatch_payload(1);
            if(tx_layout_==ChannelLayout::split){
                // The cables have disjoint payloads. Give each a turn, and use
                // the other cable immediately when the first cannot publish.
                for(unsigned attempt=0;attempt<2;++attempt){
                    unsigned p=split_turn_^attempt;
                    if(dispatch_payload(p)){split_turn_=p^1;return true;}
                }
                return false;
            }
            if(dispatch_payload(0))return true;
            for(const auto& tx:tx_){
                if(tx.state>=State::sending && tx.state<State::done && priority(tx)==0)return false;
            }
            return dispatch_payload(1);
        }catch(...){failed_=true;throw;}
    }
    unsigned progress(){healthy();try{unsigned n=0;for(unsigned k=0;k<4;++k){unsigned q=(reap_cursor_+k)%4;n+=paths_[q]->progress([&](const auto& e){tx_done(q,e);},[&](const auto& e){receive(q,e);});n+=release_ready(q);}reap_cursor_=(reap_cursor_+1)%4;return n;}catch(...){failed_=true;throw;}}
    bool poll_complete(Completion& c){healthy();for(auto& x:tx_)if(x.state==State::done){c={x.id,x.flow,x.bytes};x.state=State::free;++completed_messages;return true;}return false;}
    bool poll_receive(ChannelReceive& message){healthy();for(unsigned k=0;k<flow_capacity;++k){unsigned f=(delivery_cursor_+k)%flow_capacity;auto& flow=flows_[f];if(flow.rx_head<0)continue;auto& r=(*rx_)[flow.rx_head];if(!r.complete||r.message.sequence!=flow.rx_sequence)continue;flow.rx_head=r.next;++flow.rx_sequence;r.delivered=true;message=r.message;delivery_cursor_=(f+1)%flow_capacity;++received_messages;return true;}return false;}
    template<class F> void spans(uint32_t id,F&& fn)const{healthy();int i=hash_[hash_slot(id)];need(i>=0,"unknown RX handle");const auto& r=(*rx_)[i];need(r.delivered,"RX view before full assembly");for(unsigned n=0;n<r.count;++n){auto& f=r.fragments[n];paths_[f.path]->spans(f.rx,[&](const auto* pointer,unsigned bytes,unsigned offset,unsigned){fn(pointer,bytes,f.offset+offset);});}}
    void release(uint32_t id){healthy();try{int i=hash_[hash_slot(id)];need(i>=0&&(*rx_)[i].delivered,"RX release ownership");auto& r=(*rx_)[i];for(unsigned n=0;n<r.count;++n)paths_[r.fragments[n].path]->consume(r.fragments[n].rx.event.id);erase_hash(id);r.used=false;free_[free_count_++]=unsigned(i);++released_messages;for(unsigned q=0;q<4;++q)release_ready(q);}catch(...){failed_=true;throw;}}
    bool source_free(uint32_t offset,uint32_t bytes)const{need(bytes&&offset<control_begin&&bytes<=control_begin-offset,"source query bounds");for(unsigned p=offset/4096;p<=(offset+bytes-1)/4096;++p)if(owners_[p])return false;return true;}
    bool application_empty()const{if(failed_||free_count_!=rx_capacity)return false;for(auto& x:tx_)if(x.state!=State::free)return false;for(auto& q:rx_reserved_)for(auto n:q)if(n)return false;return true;}
    void set_bulk_tuning(unsigned chunk,unsigned per_ring_window){
        healthy();need(!sealed_&&application_empty(),"bulk tuning requires application drain");
        validate_bulk(chunk,per_ring_window);config_.bulk_chunk_bytes=chunk;config_.bulk_window=per_ring_window;max_bulk_outstanding={};max_token_repost_wait_ns={};}
    void set_bulk_window(unsigned bytes){set_bulk_tuning(config_.bulk_chunk_bytes,bytes);}
    // Precondition: caller has proved paired application counts complete. Not unilateral close.
    void begin_drain(){healthy();need(!sealed_&&application_empty(),"seal before paired application drain");sealed_=true;}
    bool empty()const{if(!sealed_||!application_empty())return false;for(unsigned q=0;q<4;++q)if(!tokens_[q].quiesced||tokens_[q].tx_live||!paths_[q]->empty())return false;return true;}
    bool failed()const{return failed_;}
};
}
