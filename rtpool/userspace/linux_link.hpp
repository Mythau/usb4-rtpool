#pragma once
#include <cstdint>
#include <stdexcept>
#include "rtpool-uapi.h"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <string>
#include <sys/stat.h>
#include "channel_mapping.hpp"

namespace rtpool {
constexpr uint32_t frames=1024, frame_bytes=4096;
class LinuxLink {
    int fd_=-1;
    bool armed=false, registered=false;
    usb4::ChannelMapping mapping_{};
    void call(unsigned long op,void* arg=nullptr){if(ioctl(fd_,op,arg)<0)throw std::runtime_error("link fd="+std::to_string(fd_)+" ioctl="+std::to_string(op)+" errno="+std::to_string(errno));}
public:
    LinuxLink()=default;
    LinuxLink(const LinuxLink&)=delete;
    // Uncertain DMA retains the descriptor; caller must retain exporter memory.
    ~LinuxLink(){if(fd_>=0 && !armed)::close(fd_);}
    rtpool_link open_link(const char* path){
        if(fd_>=0)throw std::logic_error("already open");
        fd_=::open(path,O_RDWR|O_NONBLOCK|O_CLOEXEC);if(fd_<0)throw std::runtime_error("open link");
        rtpool_link info{};call(RTPOOL_GET_LINK,&info);
        if(info.version!=RTPOOL_LINK_VERSION || info.ring_size!=frames || info.frame_size!=frame_bytes)throw std::runtime_error("link protocol geometry");
        return info;
    }
    void bind_peer(const rtpool_link& local,const rtpool_link& peer){
        if(peer.version!=local.version || peer.ring_size!=local.ring_size || peer.frame_size!=local.frame_size ||
           memcmp(peer.local_uuid,local.peer_uuid,16) || memcmp(peer.peer_uuid,local.local_uuid,16))throw std::runtime_error("peer link identity");
        rtpool_bind b{};b.version=RTPOOL_LINK_VERSION;b.peer_in_hopid=peer.in_hopid;
        memcpy(b.peer_uuid,peer.local_uuid,16);call(RTPOOL_BIND,&b);
    }
    void register_ranges(int tx,int rx,uint64_t tx_offset,uint64_t rx_offset){
        if(registered)throw std::logic_error("already registered");
        struct stat ts{},rs{};
        if(fstat(tx,&ts)||fstat(rx,&rs))throw std::runtime_error("DMA-BUF identity");
        tbstream_zc_import i{};i.version=TBSTREAM_ZC_IMPORT_VERSION;
        i.tx.fd=tx;i.rx.fd=rx;i.tx.offset=tx_offset;i.rx.offset=rx_offset;
        i.tx.length=i.rx.length=frames*frame_bytes;call(TBSTREAM_ZC_IMPORT,&i);registered=true;
        mapping_={{uint64_t(ts.st_dev),uint64_t(ts.st_ino)},{uint64_t(rs.st_dev),uint64_t(rs.st_ino)},tx_offset,rx_offset,frames*frame_bytes,true};
    }
    const usb4::ChannelMapping& mapping()const{return mapping_;}
    void prepost(){armed=true;call(TBSTREAM_ZC_ENABLE);}
    int fd() const{return fd_;}
    tbstream_zc_stats stats(){tbstream_zc_stats s{};call(TBSTREAM_ZC_GET_STATS,&s);return s;}
    rtpool_progress progress_stats(){rtpool_progress p{};call(RTPOOL_GET_PROGRESS,&p);if(p.version!=RTPOOL_PROGRESS_VERSION || p.struct_size!=sizeof(p))throw std::runtime_error("progress ABI");return p;}
    void retire(){call(RTPOOL_RETIRE);armed=false;::close(fd_);fd_=-1;}
};
}
