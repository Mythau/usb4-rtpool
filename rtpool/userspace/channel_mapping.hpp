#pragma once
#include <cstdint>
namespace usb4 {
struct BufferIdentity {uint64_t device{},inode{};bool operator==(const BufferIdentity& x)const{return device==x.device&&inode==x.inode;}};
struct ChannelMapping {BufferIdentity tx,rx;uint64_t tx_offset{},rx_offset{},bytes{};bool registered{};};
}
