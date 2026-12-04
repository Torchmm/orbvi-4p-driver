#include "model.hpp"
#include <windows.h>
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace orbvi::app {
std::uint64_t steady_ns() noexcept {
  return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}
std::wstring utf8_to_wide(const std::string& s) {
  if(s.empty()) return {};
  const int n=MultiByteToWideChar(CP_UTF8,0,s.data(),static_cast<int>(s.size()),nullptr,0);
  std::wstring out(n,L' ');
  MultiByteToWideChar(CP_UTF8,0,s.data(),static_cast<int>(s.size()),out.data(),n); return out;
}
std::string wide_to_utf8(const std::wstring& s) {
  if(s.empty()) return {};
  const int n=WideCharToMultiByte(CP_UTF8,0,s.data(),static_cast<int>(s.size()),nullptr,0,nullptr,nullptr);
  std::string out(n,' ');
  WideCharToMultiByte(CP_UTF8,0,s.data(),static_cast<int>(s.size()),out.data(),n,nullptr,nullptr); return out;
}
std::wstring format_utc_ns(std::uint64_t ns) {
  if(!ns) return L"—";
  const ULONGLONG ticks=ns/100+116444736000000000ULL;
  FILETIME ft{static_cast<DWORD>(ticks),static_cast<DWORD>(ticks>>32)};
  SYSTEMTIME st{}; if(!FileTimeToSystemTime(&ft,&st)) return L"无效时间";
  wchar_t text[64]{};
  swprintf_s(text,L"%04u-%02u-%02u %02u:%02u:%02u.%03u UTC",st.wYear,st.wMonth,st.wDay,
             st.wHour,st.wMinute,st.wSecond,st.wMilliseconds);
  return text;
}
std::string session_hex(const usb::SessionId& id) {
  std::ostringstream s; s<<std::hex<<std::setfill('0');
  for(auto b:id.bytes) s<<std::setw(2)<<static_cast<unsigned>(b); return s.str();
}
namespace {
const std::uint8_t* pixels(const usb::ImageFrame& f) {
  const auto& d=f.descriptor;
  const auto offset=usb::image_descriptor_size(d.payload_version);
  const auto bytes=static_cast<std::uint64_t>(d.stride)*d.height*3/2;
  if(!offset || d.pixel_format!=usb::PixelFormat::nv12 || !d.width || !d.height ||
     (d.width&1U) || (d.height&1U) || d.stride<d.width || bytes!=d.data_size ||
     bytes>usb::kMaxImageDataSize || f.message.payload.size()!=offset+bytes)
    throw std::invalid_argument("invalid NV12 preview/recording geometry");
  return f.message.payload.data()+offset;
}
}
std::vector<std::uint8_t> compact_nv12(const usb::ImageFrame& f) {
  const auto* p=pixels(f); const auto& d=f.descriptor;
  const auto y=static_cast<std::size_t>(d.width)*d.height;
  std::vector<std::uint8_t> out(y*3/2);
  for(unsigned plane=0;plane<2;++plane) {
    const auto* src=p+(plane?static_cast<std::size_t>(d.stride)*d.height:0);
    auto* dst=out.data()+(plane?y:0);
    for(unsigned row=0;row<(plane?d.height/2:d.height);++row)
      std::copy_n(src+static_cast<std::size_t>(row)*d.stride,d.width,dst+static_cast<std::size_t>(row)*d.width);
  }
  return out;
}
BgraImage nv12_to_bgra(const usb::ImageFrame& f, std::uint32_t maximum_width) {
  const auto* src=pixels(f); const auto& d=f.descriptor;
  BgraImage out;
  out.width=maximum_width?std::min(maximum_width,d.width):d.width;
  out.height=std::max<std::uint32_t>(1,static_cast<std::uint32_t>(static_cast<std::uint64_t>(d.height)*out.width/d.width));
  out.pixels.resize(static_cast<std::size_t>(out.width)*out.height*4);
  const auto* uv=src+static_cast<std::size_t>(d.stride)*d.height;
  auto clamp=[](int x){return static_cast<std::uint8_t>(std::clamp(x,0,255));};
  for(unsigned y=0;y<out.height;++y) {
    const auto sy=static_cast<std::uint64_t>(y)*d.height/out.height;
    for(unsigned x=0;x<out.width;++x) {
      const auto sx=static_cast<std::uint64_t>(x)*d.width/out.width;
      const int c=std::max(0,static_cast<int>(src[sy*d.stride+sx])-16);
      const auto pos=(sy/2)*d.stride+(sx&~std::uint64_t{1});
      const int u=static_cast<int>(uv[pos])-128,v=static_cast<int>(uv[pos+1])-128;
      auto* p=out.pixels.data()+(static_cast<std::size_t>(y)*out.width+x)*4;
      p[0]=clamp((298*c+516*u+128)>>8); p[1]=clamp((298*c-100*u-208*v+128)>>8);
      p[2]=clamp((298*c+409*v+128)>>8); p[3]=255;
    }
  }
  return out;
}
}
