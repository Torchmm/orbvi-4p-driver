#include "window.hpp"
#include "controller.hpp"
#include "recording.hpp"
#include <commctrl.h>
#include <shobjidl.h>
#include <windowsx.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace orbvi::app {
namespace {
constexpr UINT kNotify = WM_APP + 10;
constexpr UINT_PTR kTimer = 1;
constexpr COLORREF kCanvas = RGB(243,246,250), kWhite = RGB(255,255,255);
constexpr COLORREF kText = RGB(28,43,64), kMuted = RGB(104,120,141);
constexpr COLORREF kLine = RGB(222,229,238), kBlue = RGB(36,103,221);
constexpr COLORREF kAmber = RGB(168,102,18), kRed = RGB(184,57,62);
enum Id {
  Device = 100, Refresh, Connect, Disconnect, Start, Stop, Screenshot,
  Profile, Trigger, ImuHz, Camera, Exposure, ExposureUs, Analog, Digital,
  Read, Stage, Save, Folder, Browse, Video, Imu, Bitrate, Record, EndRecord, Logs,
};
struct Label { RECT rect; std::wstring text; COLORREF color; int font; UINT format; };
std::wstring number(std::uint64_t n) { return std::to_wstring(n); }
std::wstring decimal(double n, int precision = 1) {
  std::wostringstream s; s << std::fixed << std::setprecision(precision) << n; return s.str();
}
void fill(HDC dc, RECT r, COLORREF c) {
  const HBRUSH b = CreateSolidBrush(c); FillRect(dc, &r, b); DeleteObject(b);
}
void rounded(HDC dc, RECT r, COLORREF bg, COLORREF border, int radius) {
  HBRUSH b = CreateSolidBrush(bg); HPEN p = CreatePen(PS_SOLID, 1, border);
  auto ob = SelectObject(dc,b); auto op = SelectObject(dc,p);
  RoundRect(dc,r.left,r.top,r.right,r.bottom,radius,radius);
  SelectObject(dc,ob); SelectObject(dc,op); DeleteObject(b); DeleteObject(p);
}

class Window {
 public:
  explicit Window(WindowOptions o) : options_(std::move(o)) {}
  ~Window() {
    controller_.set_notify({});
    for (auto f : fonts_) if (f) DeleteObject(f);
    if (edit_brush_) DeleteObject(edit_brush_);
  }
  int run(HINSTANCE instance, int show) {
    instance_ = instance; hidden_ = show == SW_HIDE;
    INITCOMMONCONTROLSEX ic{sizeof(ic),ICC_STANDARD_CLASSES}; InitCommonControlsEx(&ic);
    WNDCLASSEXW wc{sizeof(wc)}; wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = proc; wc.hInstance = instance; wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.hIcon = LoadIconW(nullptr, IDI_APPLICATION); wc.hIconSm = wc.hIcon;
    wc.lpszClassName = L"OrbviCaptureWindow";
    if (!RegisterClassExW(&wc) && GetLastError() != ERROR_CLASS_ALREADY_EXISTS) return 3;
    const UINT dpi = GetDpiForSystem();
    RECT wr{0,0,MulDiv(1480,dpi,96),MulDiv(940,dpi,96)};
    AdjustWindowRectExForDpi(&wr,WS_OVERLAPPEDWINDOW,FALSE,0,dpi);
    if(!hidden_) {
      RECT work{};
      if(SystemParametersInfoW(SPI_GETWORKAREA,0,&work,0)) {
        wr.right=std::min(wr.right,work.right-work.left);wr.bottom=std::min(wr.bottom,work.bottom-work.top);
      }
    }
    hwnd_ = CreateWindowExW(0,wc.lpszClassName,L"ORBVI · USB 采集控制台",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,
      CW_USEDEFAULT,CW_USEDEFAULT,wr.right-wr.left,wr.bottom-wr.top,nullptr,nullptr,instance,this);
    if (!hwnd_) return 3;
    if (!hidden_) { ShowWindow(hwnd_,show); UpdateWindow(hwnd_); }
    MSG msg{}; while (GetMessageW(&msg,nullptr,0,0)>0) {
      if (!IsDialogMessageW(hwnd_,&msg)) { TranslateMessage(&msg); DispatchMessageW(&msg); }
    }
    return static_cast<int>(msg.wParam);
  }

 private:
  HINSTANCE instance_{}; HWND hwnd_{}, logs_hwnd_{}, logs_edit_{}; WindowOptions options_; AppController controller_;
  ControllerSnapshot state_; std::map<int,HWND> controls_; std::map<int,RECT> control_rects_;
  std::vector<Label> labels_; std::array<HFONT,5> fonts_{}; HBRUSH edit_brush_{};
  std::array<RECT,4> tiles_{}; RECT params_{}, telemetry_{}, output_{};
  int dpi_ = 96, width_ = 1480, height_ = 940;
  int revision_y_ = 650, note_y_ = 676; bool compact_ = false;
  bool loading_ = false, dirty_ = false, hidden_ = false, closing_ = false;
  bool have_params_ = false, smoke_idle_ = false, smoke_stream_ = false;
  bool smoke_record_ = false, smoke_stop_ = false, screenshot_done_ = false;
  std::uint32_t loaded_revision_ = 0;
  std::vector<DeviceInfo> devices_;
  int smoke_phase_ = 0; std::uint64_t began_ = 0, phase_time_ = 0;
  RecordingStatus final_recording_; std::wstring ui_error_;
  std::uint64_t last_paint_ = 0; size_t log_size_ = 0; std::wstring log_last_; int result_ = 0;

  int px(int n) const { return MulDiv(n,dpi_,96); }
  RECT rect(int x,int y,int w,int h) const { return {px(x),px(y),px(x+w),px(y+h)}; }
  HWND control(int id) const { auto it=controls_.find(id); return it==controls_.end()?nullptr:it->second; }
  void text(HDC dc,const std::wstring& str,RECT r,int font=1,COLORREF color=kText,UINT flags=DT_LEFT|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS) {
    auto old=SelectObject(dc,fonts_[font]); SetBkMode(dc,TRANSPARENT); SetTextColor(dc,color);
    DrawTextW(dc,str.c_str(),static_cast<int>(str.size()),&r,flags); SelectObject(dc,old);
  }
  void label(int x,int y,int w,int h,const std::wstring& value,int font=2,COLORREF color=kMuted,UINT flags=DT_LEFT|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS) {
    labels_.push_back({rect(x,y,w,h),value,color,font,flags});
  }
  void place(int id,int x,int y,int w,int h) {
    RECT r=rect(x,y,w,h); control_rects_[id]=r;
    SetWindowPos(control(id),nullptr,r.left,r.top,r.right-r.left,r.bottom-r.top,SWP_NOZORDER|SWP_NOACTIVATE);
  }
  void make(int id,const wchar_t* cls,const wchar_t* caption,DWORD style=0,DWORD ex=0) {
    HWND child=CreateWindowExW(ex,cls,caption,WS_CHILD|WS_VISIBLE|WS_TABSTOP|style,0,0,1,1,hwnd_,reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),instance_,nullptr);
    controls_[id]=child; SendMessageW(child,WM_SETFONT,reinterpret_cast<WPARAM>(fonts_[1]),FALSE);
  }
  void button(int id,const wchar_t* caption) { make(id,L"BUTTON",caption,BS_OWNERDRAW); }
  void edit(int id,const wchar_t* value) { make(id,L"EDIT",value,ES_AUTOHSCROLL|WS_BORDER); SendMessageW(control(id),EM_SETMARGINS,EC_LEFTMARGIN|EC_RIGHTMARGIN,MAKELPARAM(px(8),px(8))); }
  void combo(int id) { make(id,L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_VSCROLL); SendMessageW(control(id),CB_SETITEMHEIGHT,static_cast<WPARAM>(-1),px(25)); }
  void item(int id,const std::wstring& value) { SendMessageW(control(id),CB_ADDSTRING,0,reinterpret_cast<LPARAM>(value.c_str())); }
  int selected(int id) { return static_cast<int>(SendMessageW(control(id),CB_GETCURSEL,0,0)); }
  void select(int id,int value) { SendMessageW(control(id),CB_SETCURSEL,value,0); }
  void set(int id,const std::wstring& v) { SetWindowTextW(control(id),v.c_str()); }
  std::wstring get(int id) const {
    const int n=GetWindowTextLengthW(control(id)); std::wstring s(static_cast<size_t>(n)+1,L'\0');
    GetWindowTextW(control(id),s.data(),n+1); s.resize(n); return s;
  }
  bool checked(int id) const { return SendMessageW(control(id),BM_GETCHECK,0,0)==BST_CHECKED; }
  std::filesystem::path recording_directory(const std::filesystem::path& parent) const {
    SYSTEMTIME t{};GetLocalTime(&t);wchar_t name[96]{};
    swprintf_s(name,L"capture_%04u%02u%02u_%02u%02u%02u_%03u_%llu%s",t.wYear,t.wMonth,t.wDay,t.wHour,t.wMinute,t.wSecond,t.wMilliseconds,
      static_cast<unsigned long long>(steady_ns()%1000000ULL),state_.simulated?L"_SIMULATED":L"");
    return parent/name;
  }
  void enable(int id,bool b) { if ((IsWindowEnabled(control(id))!=FALSE)!=b) EnableWindow(control(id),b); }
  void fonts() {
    for (auto& f: fonts_) { if(f) DeleteObject(f); f=nullptr; }
    const int sizes[]={26,14,12,11,18};
    for (int i=0;i<5;++i) fonts_[i]=CreateFontW(-px(sizes[i]),0,0,0,(i==0||i==4)?FW_SEMIBOLD:FW_NORMAL,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");
    for(auto [id,c]:controls_) { (void)id; SendMessageW(c,WM_SETFONT,reinterpret_cast<WPARAM>(fonts_[1]),TRUE); }
    if(logs_edit_) SendMessageW(logs_edit_,WM_SETFONT,reinterpret_cast<WPARAM>(fonts_[1]),TRUE);
  }
  void create() {
    loading_=true;dpi_=GetDpiForWindow(hwnd_); fonts(); edit_brush_=CreateSolidBrush(kWhite);
    combo(Device); button(Refresh,L"刷新"); button(Connect,L"连接"); button(Disconnect,L"断开");
    button(Start,L"开始采集"); button(Stop,L"停止"); button(Screenshot,L"同组截图");
    button(Logs,L"诊断日志");
    combo(Profile);
    for(unsigned i=0;i<usb::kImageResolutions.size();++i) {
      auto r=usb::kImageResolutions[i]; item(Profile,L"P"+number(i)+L"   "+number(r.width)+L" × "+number(r.height));
    }
    select(Profile,0); edit(Trigger,L"10"); edit(ImuHz,L"1000"); combo(Camera);
    item(Camera,L"全部相机 · 四路联动"); for(int i=0;i<4;++i) item(Camera,L"CAM "+number(i)); select(Camera,0);
    combo(Exposure); item(Exposure,L"BSP 默认"); item(Exposure,L"自动曝光"); item(Exposure,L"手动曝光"); select(Exposure,0);
    edit(ExposureUs,L"10000"); edit(Analog,L"1000"); edit(Digital,L"1000");
    button(Read,L"读取"); button(Stage,L"暂存参数"); button(Save,L"SAVE · 板端保存");
    std::error_code ec; auto folder=std::filesystem::current_path(ec)/L"captures";
    if(!options_.smoke_directory.empty()) folder=options_.smoke_directory;
    edit(Folder,folder.c_str()); button(Browse,L"选择目录");
    make(Video,L"BUTTON",L"四路 MP4",BS_AUTOCHECKBOX); make(Imu,L"BUTTON",L"IMU CSV",BS_AUTOCHECKBOX);
    SendMessageW(control(Video),BM_SETCHECK,BST_CHECKED,0); SendMessageW(control(Imu),BM_SETCHECK,BST_CHECKED,0);
    edit(Bitrate,L"12"); button(Record,L"开始录制"); button(EndRecord,L"结束录制");
    controller_.set_notify([h=hwnd_] { PostMessageW(h,kNotify,0,0); });
    began_=steady_ns(); phase_time_=began_; SetTimer(hwnd_,kTimer,100,nullptr); controller_.refresh_devices();
    loading_=false;dirty_=false;layout(); update();
  }

  void layout() {
    RECT r{}; GetClientRect(hwnd_,&r); width_=MulDiv(r.right,96,dpi_); height_=MulDiv(r.bottom,96,dpi_);
    const int w=width_, h=height_, side=330, gap=16, margin=24;
    const int sx=w-margin-side, leftw=sx-margin-gap;
    labels_.clear();
    label(24,17,125,40,L"ORBVI",0,kText); label(159,22,360,30,L"USB 采集控制台",4,kMuted);
    place(Logs,500,22,100,28);
    label(24,61,60,20,L"设备",2); place(Device,72,62,std::max(190,leftw-470),250);
    const int dx=72+std::max(190,leftw-470)+10;
    place(Refresh,dx,62,60,32); place(Connect,dx+68,62,66,32); place(Disconnect,dx+142,62,66,32);
    place(Start,w-370,62,116,32); place(Stop,w-246,62,74,32); place(Screenshot,w-164,62,140,32);
    label(24,112,leftw-200,25,L"四目实时预览",4,kText);
    label(leftw-200,115,224,20,L"NV12 → BGRA · 保持板端方向",3,kMuted,DT_RIGHT|DT_SINGLELINE|DT_VCENTER);
    const int preview_y=147, preview_h=std::max(190,h-147-268);
    const int tw=(leftw-gap)/2, th=(preview_h-gap)/2;
    for(int i=0;i<4;++i) tiles_[i]=rect(margin+(i%2)*(tw+gap),preview_y+(i/2)*(th+gap),tw,th);
    params_=rect(sx,112,side,h-112-124);
    label(sx+20,125,side-40,29,L"采集参数",4,kText);
    compact_=h<850;
    if(!compact_) label(sx+20,160,side-40,20,L"全局设置",2,kMuted);
    const auto cy=[this](int regular,int condensed){return compact_?condensed:regular;};
    label(sx+20,cy(187,159),92,23,L"图像分辨率"); place(Profile,sx+120,cy(184,156),side-140,280);
    label(sx+20,cy(225,190),92,23,L"触发频率 Hz"); place(Trigger,sx+120,cy(222,187),side-140,27);
    label(sx+20,cy(263,221),92,23,L"IMU 频率 Hz"); place(ImuHz,sx+120,cy(260,218),side-140,27);
    label(sx+20,cy(303,248),side-40,20,L"曝光与增益 · 按相机暂存",2,kMuted);
    place(Camera,sx+20,cy(331,273),side-40,220);
    label(sx+20,cy(371,307),92,23,L"曝光模式"); place(Exposure,sx+120,cy(368,304),side-140,160);
    label(sx+20,cy(409,338),92,23,L"曝光时间 μs"); place(ExposureUs,sx+120,cy(406,335),side-140,27);
    label(sx+20,cy(447,369),92,23,L"模拟增益 ×1000"); place(Analog,sx+120,cy(444,366),side-140,27);
    label(sx+20,cy(485,400),92,23,L"数字增益 ×1000"); place(Digital,sx+120,cy(482,397),side-140,27);
    place(Read,sx+20,cy(528,433),74,30); place(Stage,sx+104,cy(528,433),side-124,30);
    place(Save,sx+20,cy(572,472),side-40,32);
    revision_y_=cy(650,510);note_y_=cy(676,537);
    if(!compact_) label(sx+20,614,side-40,28,L"暂存用于下次 START；SAVE 独立写入板端。",3,kMuted,DT_LEFT|DT_WORDBREAK);
    telemetry_=rect(24,h-244,leftw,116);
    output_=rect(24,h-112,w-48,90);
    label(40,h-106,65,28,L"输出",4,kText);
    place(Folder,100,h-100,std::max(200,w-858),28); place(Browse,std::max(310,w-748),h-100,90,28);
    place(Video,w-644,h-100,100,28); place(Imu,w-540,h-100,92,28);
    label(w-444,h-99,53,28,L"Mbps",3); place(Bitrate,w-395,h-100,54,28);
    place(Record,w-326,h-100,140,30); place(EndRecord,w-174,h-100,134,30);
    InvalidateRect(hwnd_,nullptr,FALSE);
  }

  void populate_devices() {
    bool changed=devices_.size()!=state_.devices.size();
    if(!changed) for(size_t i=0;i<devices_.size();++i) {
      const auto& a=devices_[i];const auto& b=state_.devices[i];
      if(a.path!=b.path||a.label!=b.label||a.diagnostic!=b.diagnostic||a.serial!=b.serial||a.winusb_ready!=b.winusb_ready||a.simulated!=b.simulated||a.vendor_id!=b.vendor_id||a.product_id!=b.product_id) {changed=true;break;}
    }
    if(!changed) {
      if(state_.connected) for(size_t i=0;i<devices_.size();++i) if(devices_[i].path==state_.device.path&&selected(Device)!=static_cast<int>(i)) select(Device,static_cast<int>(i));
      return;
    }
    int current=selected(Device); std::wstring old=current>=0&&static_cast<size_t>(current)<devices_.size()?devices_[current].path:L"";
    devices_=state_.devices; SendMessageW(control(Device),CB_RESETCONTENT,0,0); int chosen=0;
    for(size_t i=0;i<devices_.size();++i) {
      auto& d=devices_[i]; std::wstring v=d.simulated?L"[演示 / SIMULATED] ":L"[USB] ";
      v+=d.label; if(!d.serial.empty()) v+=L" · "+d.serial;
      if(!d.simulated&&!d.winusb_ready) v+=L" · 未就绪";
      item(Device,v); if(d.path==(state_.connected?state_.device.path:old)) chosen=static_cast<int>(i);
    }
    select(Device,devices_.empty()?-1:chosen);
  }
  bool parameter_focus() const {
    const HWND focus=GetFocus(); for(int i=Profile;i<=Digital;++i) if(focus==control(i)) return true; return false;
  }
  void load_parameters() {
    loading_=true; const auto& p=state_.parameters.pending;
    select(Profile,static_cast<int>(p.resolution_profile)); set(Trigger,number(p.trigger_hz)); set(ImuHz,number(p.imu_hz));
    load_camera(); loaded_revision_=state_.parameters.pending_revision; have_params_=true; loading_=false;
  }
  void load_camera() {
    const bool before=loading_; loading_=true;
    int camera=selected(Camera)-1; if(camera<0||camera>3) camera=0;
    const auto& c=state_.parameters.pending.cameras[camera];
    select(Exposure,static_cast<int>(c.exposure_mode)); set(ExposureUs,number(c.exposure_us));
    set(Analog,number(c.analog_gain_milli)); set(Digital,number(c.digital_gain_milli)); loading_=before;
  }
  void update() {
    state_=controller_.snapshot(); populate_devices();
    if(!state_.parameters_valid) { have_params_=false;loaded_revision_=0; }
    if(state_.parameters_valid&&!dirty_&&!parameter_focus()&&(!have_params_||loaded_revision_!=state_.parameters.pending_revision)) load_parameters();
    const bool capturing=state_.streaming||state_.device_state==usb::ControlState::starting||
      state_.device_state==usb::ControlState::streaming||state_.device_state==usb::ControlState::stopping;
    const bool idle=state_.connected&&!state_.busy&&!capturing&&!state_.recording.active&&!state_.recording.stopping;
    const bool params=idle&&state_.parameters_valid;
    enable(Device,!state_.connected&&!state_.busy); enable(Refresh,!state_.busy&&!state_.connected);
    const int selected_device=selected(Device);
    enable(Connect,!state_.connected&&!state_.busy&&selected_device>=0&&
      static_cast<size_t>(selected_device)<devices_.size()&&can_connect_device(devices_[selected_device]));
    enable(Disconnect,state_.connected&&!state_.busy&&!state_.recording.stopping);
    enable(Start,idle&&state_.parameters_valid); enable(Stop,state_.connected&&capturing&&!state_.busy&&!state_.recording.stopping);
    enable(Screenshot,state_.streaming&&!state_.busy&&state_.latest_group!=nullptr);
    for(int id=Profile;id<=Digital;++id) enable(id,params);
    enable(Read,idle); enable(Stage,params); enable(Save,params&&!dirty_);
    enable(ExposureUs,params&&selected(Exposure)==2); enable(Analog,params&&selected(Exposure)==2); enable(Digital,params&&selected(Exposure)==2);
    const bool recording=state_.recording.active||state_.recording.stopping;
    for(int id:{Folder,Browse,Video,Imu,Bitrate}) enable(id,!recording&&!state_.busy);
    enable(Record,state_.streaming&&!state_.busy&&!recording&&(checked(Video)||checked(Imu)));
    enable(EndRecord,state_.recording.active&&!state_.recording.stopping&&!state_.busy);
    update_logs();
    const auto now=steady_ns();
    if(now-last_paint_>80000000ULL) { InvalidateRect(hwnd_,nullptr,FALSE); last_paint_=now; }
    automatic(now);
    if(closing_&&!state_.busy&&!state_.recording.active&&!state_.recording.stopping&&!state_.streaming) { DestroyWindow(hwnd_); }
  }

  bool integer(int id,std::uint32_t& value,std::uint32_t min,std::uint32_t max,const wchar_t* name) {
    const auto str=get(id); wchar_t* end=nullptr; errno=0;
    const unsigned long n=wcstoul(str.c_str(),&end,10);
    if(str.empty()||str[0]==L'-'||errno||!end||*end||n<min||n>max) {
      ui_error_=std::wstring(name)+L"范围为 "+number(min)+L"–"+number(max); SetFocus(control(id));
      SendMessageW(control(id),EM_SETSEL,0,-1); InvalidateRect(hwnd_,nullptr,FALSE); return false;
    }
    value=static_cast<std::uint32_t>(n); return true;
  }
  void stage() {
    if(!state_.parameters_valid) return;
    ParameterEdit e; e.desired=state_.parameters.pending;
    if(!integer(Trigger,e.desired.trigger_hz,1,30,L"触发频率")||!integer(ImuHz,e.desired.imu_hz,1,4000,L"IMU 频率")) return;
    const int p=selected(Profile); if(p<0||p>8) return; e.desired.resolution_profile=static_cast<unsigned>(p);
    int cam=selected(Camera); e.camera_mask=cam<=0?15U:1U<<(cam-1);
    usb::CameraParameters c; c.exposure_mode=static_cast<usb::ExposureMode>(std::max(0,selected(Exposure)));
    if(!integer(ExposureUs,c.exposure_us,1,1000000,L"曝光时间")||!integer(Analog,c.analog_gain_milli,1000,256000,L"模拟增益")||!integer(Digital,c.digital_gain_milli,1000,256000,L"数字增益")) return;
    for(int i=0;i<4;++i) if(e.camera_mask&(1U<<i)) e.desired.cameras[i]=c;
    std::string error; if(!usb::valid_device_parameters(e.desired,error)) { ui_error_=L"参数未暂存："+utf8_to_wide(error); return; }
    dirty_=false; ui_error_.clear(); controller_.stage_parameters(e);
  }
  void folder_dialog() {
    IFileOpenDialog* dlg=nullptr;
    if(FAILED(CoCreateInstance(CLSID_FileOpenDialog,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dlg)))) { ui_error_=L"无法打开文件夹选择器";return; }
    DWORD flags=0; dlg->GetOptions(&flags); dlg->SetOptions(flags|FOS_PICKFOLDERS|FOS_FORCEFILESYSTEM|FOS_PATHMUSTEXIST);
    dlg->SetTitle(L"选择采集输出目录");
    if(SUCCEEDED(dlg->Show(hwnd_))) {
      IShellItem* item=nullptr;
      if(SUCCEEDED(dlg->GetResult(&item))) { PWSTR path=nullptr; if(SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH,&path))) { set(Folder,path);CoTaskMemFree(path); } item->Release(); }
    }
    dlg->Release();
  }
  static LRESULT CALLBACK log_proc(HWND h,UINT msg,WPARAM wp,LPARAM lp) {
    Window* self=reinterpret_cast<Window*>(GetWindowLongPtrW(h,GWLP_USERDATA));
    if(msg==WM_NCCREATE) {
      self=static_cast<Window*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
      SetWindowLongPtrW(h,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self));
    }
    if(!self) return DefWindowProcW(h,msg,wp,lp);
    if(msg==WM_SIZE&&self->logs_edit_) {
      MoveWindow(self->logs_edit_,0,0,LOWORD(lp),HIWORD(lp),TRUE);return 0;
    }
    if(msg==WM_CLOSE) { ShowWindow(h,SW_HIDE);return 0; }
    return DefWindowProcW(h,msg,wp,lp);
  }
  void show_logs() {
    if(!logs_hwnd_) {
      WNDCLASSW wc{};wc.hInstance=instance_;wc.lpfnWndProc=log_proc;wc.lpszClassName=L"OrbviDiagnosticLogs";
      wc.hCursor=LoadCursorW(nullptr,IDC_ARROW);RegisterClassW(&wc);
      logs_hwnd_=CreateWindowExW(WS_EX_TOOLWINDOW,wc.lpszClassName,L"ORBVI · 诊断日志（只读）",WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,CW_USEDEFAULT,px(880),px(500),hwnd_,nullptr,instance_,this);
      logs_edit_=CreateWindowExW(0,L"EDIT",L"",WS_CHILD|WS_VISIBLE|WS_VSCROLL|WS_HSCROLL|ES_READONLY|ES_MULTILINE|ES_AUTOVSCROLL|ES_AUTOHSCROLL,
        0,0,1,1,logs_hwnd_,nullptr,instance_,nullptr);
      SendMessageW(logs_edit_,WM_SETFONT,reinterpret_cast<WPARAM>(fonts_[1]),FALSE);
      SendMessageW(logs_edit_,EM_SETLIMITTEXT,1024*1024,0);
      RECT client{};GetClientRect(logs_hwnd_,&client);MoveWindow(logs_edit_,0,0,client.right,client.bottom,TRUE);
      log_size_=static_cast<size_t>(-1);
    }
    update_logs();ShowWindow(logs_hwnd_,SW_SHOWNORMAL);SetForegroundWindow(logs_hwnd_);
  }
  void update_logs() {
    const std::wstring last=state_.log.empty()?L"":state_.log.back();
    if(!logs_edit_||(log_size_==state_.log.size()&&log_last_==last)) return;
    const int first=static_cast<int>(SendMessageW(logs_edit_,EM_GETFIRSTVISIBLELINE,0,0));
    const int count=static_cast<int>(SendMessageW(logs_edit_,EM_GETLINECOUNT,0,0));
    RECT r{};GetClientRect(logs_edit_,&r);
    const bool at_end=first+std::max(1,static_cast<int>(r.bottom)/px(19))>=count;
    std::wstring all;
    for(const auto& line:state_.log) {all+=line;all+=L"\r\n";}
    SetWindowTextW(logs_edit_,all.c_str());
    if(at_end) {SendMessageW(logs_edit_,EM_SETSEL,all.size(),all.size());SendMessageW(logs_edit_,EM_SCROLLCARET,0,0);}
    else SendMessageW(logs_edit_,EM_LINESCROLL,0,first);
    log_size_=state_.log.size();log_last_=last;
  }
  void command(int id,int notification) {
    if(loading_) return;
    if(id>=Profile&&id<=Digital&&(notification==EN_CHANGE||notification==CBN_SELCHANGE)) {
      if(id==Camera) { if(!dirty_&&state_.parameters_valid) load_camera(); }
      else dirty_=true;
      if(id==Exposure) update(); InvalidateRect(hwnd_,nullptr,FALSE); return;
    }
    if(notification!=BN_CLICKED) return;
    ui_error_.clear();
    switch(id) {
      case Refresh: controller_.refresh_devices();break;
      case Connect: { const int i=selected(Device); if(i>=0&&static_cast<size_t>(i)<devices_.size()&&can_connect_device(devices_[i])) { dirty_=false;controller_.connect(devices_[i]); } break; }
      case Disconnect: controller_.disconnect();break;
      case Start: controller_.start_capture();break;
      case Stop: controller_.stop_capture();break;
      case Screenshot: if(!get(Folder).empty()) controller_.screenshot(get(Folder)); else ui_error_=L"请填写输出目录";break;
      case Read: dirty_=false;have_params_=false;controller_.read_parameters();break;
      case Stage: stage();break;
      case Save: controller_.save_parameters();break;
      case Browse: folder_dialog();break;
      case Logs: show_logs();break;
      case Record: {
        RecordingOptions o; if(!integer(Bitrate,o.bitrate_mbps,1,200,L"视频码率")) break;
        const auto parent=get(Folder); if(parent.empty()) { ui_error_=L"请填写输出目录";break; }
        o.directory=recording_directory(parent);
        o.video=checked(Video);o.imu=checked(Imu);o.fps=(state_.parameters.flags&usb::kParametersStartupValid)?state_.parameters.startup.trigger_hz:state_.parameters.pending.trigger_hz;controller_.start_recording(o); break;
      }
      case EndRecord: controller_.stop_recording();break;
      default:break;
    }
    update();
  }

  void draw_button(const DRAWITEMSTRUCT& d) {
    wchar_t caption[96]{};GetWindowTextW(d.hwndItem,caption,96);
    const bool disabled=(d.itemState&ODS_DISABLED)!=0, down=(d.itemState&ODS_SELECTED)!=0;
    const bool primary=d.CtlID==Start||d.CtlID==Record;
    COLORREF bg=disabled?RGB(239,242,247):primary?(down?RGB(25,79,182):kBlue):down?RGB(228,235,247):kWhite;
    COLORREF fg=disabled?RGB(159,170,185):primary?kWhite:(d.CtlID==EndRecord||d.CtlID==Stop)?kRed:kText;
    rounded(d.hDC,d.rcItem,bg,primary&&!disabled?bg:kLine,px(8)); text(d.hDC,caption,d.rcItem,1,fg,DT_CENTER|DT_VCENTER|DT_SINGLELINE);
    if(d.itemState&ODS_FOCUS) { RECT focus=d.rcItem;InflateRect(&focus,-px(4),-px(4));DrawFocusRect(d.hDC,&focus); }
  }
  void paint_tile(HDC dc,int i) {
    const RECT r=tiles_[i]; rounded(dc,r,kWhite,kLine,px(12));
    text(dc,L"CAM "+number(i),{r.left+px(14),r.top+px(7),r.left+px(100),r.top+px(32)},2,kText);
    std::wstring detail=L"等待采集";
    auto image=state_.previews[i]; if(image) detail=number(image->width)+L" × "+number(image->height)+L" · NV12";
    if(image&&state_.latest_group) {
      const auto& source=state_.latest_group->images.frames[i].descriptor;
      detail=number(source.width)+L" × "+number(source.height)+L" · NV12";
    }
    text(dc,detail,{r.left+px(100),r.top+px(7),r.right-px(14),r.top+px(32)},3,kMuted,DT_RIGHT|DT_VCENTER|DT_SINGLELINE);
    RECT area{r.left+px(9),r.top+px(39),r.right-px(9),r.bottom-px(9)};
    fill(dc,area,RGB(17,24,35));
    if(image&&image->width&&image->height&&image->pixels.size()>=static_cast<size_t>(image->width)*image->height*4) {
      const double scale=std::min(double(area.right-area.left)/image->width,double(area.bottom-area.top)/image->height);
      const int iw=std::max(1,static_cast<int>(image->width*scale)),ih=std::max(1,static_cast<int>(image->height*scale));
      const int x=area.left+(area.right-area.left-iw)/2,y=area.top+(area.bottom-area.top-ih)/2;
      BITMAPINFO bi{};bi.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);bi.bmiHeader.biWidth=image->width;
      bi.bmiHeader.biHeight=-static_cast<LONG>(image->height);bi.bmiHeader.biPlanes=1;bi.bmiHeader.biBitCount=32;bi.bmiHeader.biCompression=BI_RGB;
      SetStretchBltMode(dc,COLORONCOLOR);StretchDIBits(dc,x,y,iw,ih,0,0,image->width,image->height,image->pixels.data(),&bi,DIB_RGB_COLORS,SRCCOPY);
    } else {
      text(dc,L"CAM "+number(i),{area.left,area.top+(area.bottom-area.top)/2-px(27),area.right,area.top+(area.bottom-area.top)/2},4,RGB(159,177,201),DT_CENTER|DT_SINGLELINE|DT_VCENTER);
      if(area.bottom-area.top>px(115)) text(dc,state_.connected?L"已连接 · 点击「开始采集」":L"连接设备后开始采集",{area.left,area.top+(area.bottom-area.top)/2+px(3),area.right,area.top+(area.bottom-area.top)/2+px(28)},2,RGB(118,138,163),DT_CENTER|DT_SINGLELINE|DT_VCENTER);
    }
    if(state_.simulated) {
      RECT badge{area.left+px(8),area.bottom-px(30),area.left+px(160),area.bottom-px(7)};
      fill(dc,badge,RGB(90,57,13));text(dc,L"演示画面 · SIMULATED",badge,3,RGB(255,215,147),DT_CENTER|DT_SINGLELINE|DT_VCENTER);
    }
  }
  void paint(HDC dc) {
    RECT client{};GetClientRect(hwnd_,&client);fill(dc,client,kCanvas);
    fill(dc,rect(0,0,width_,103),kWhite);
    fill(dc,rect(0,102,width_,1),kLine);
    rounded(dc,params_,kWhite,kLine,px(12));rounded(dc,telemetry_,kWhite,kLine,px(12));rounded(dc,output_,kWhite,kLine,px(12));
    for(const auto& l:labels_) text(dc,l.text,l.rect,l.font,l.color,l.format);
    for(int i=0;i<4;++i) paint_tile(dc,i);
    const int sx=width_-354;
    std::wstring badge=state_.simulated?L"演示模式 / SIMULATED":state_.streaming?L"● 采集中":state_.connected?L"已连接 · 空闲":L"设备未连接";
    if(state_.busy) badge+=L" · 处理中";
    text(dc,badge,rect(width_-480,20,456,30),1,state_.simulated?kAmber:state_.streaming?kBlue:kMuted,DT_RIGHT|DT_SINGLELINE|DT_VCENTER);
    const auto& p=state_.parameters;
    const std::wstring pending=state_.parameters_valid?L"r"+number(p.pending_revision):L"—";
    const std::wstring saved=state_.parameters_valid&&(p.flags&usb::kParametersSavedValid)?L"r"+number(p.saved_revision):L"—";
    const std::wstring startup=state_.parameters_valid&&(p.flags&usb::kParametersStartupValid)?L"r"+number(p.startup_revision):L"—";
    text(dc,L"暂存 "+pending+L"   已保存 "+saved+L"   启动 "+startup,rect(sx+20,revision_y_,290,22),3,state_.parameters_valid?kMuted:RGB(170,180,193));
    std::wstring note=(p.flags&usb::kParametersSaveUncertain)?L"保存结果不确定 · 请重新读取确认。":L"";
    note+=dirty_?L"有未暂存编辑 · 先暂存，再 SAVE。":L"启动快照不代表硬件读回。";
    if(!compact_||height_>=700) text(dc,note,rect(sx+20,note_y_,290,34),3,(dirty_||(p.flags&usb::kParametersSaveUncertain))?kAmber:kMuted,DT_LEFT|DT_WORDBREAK);
    else if(p.flags&usb::kParametersSaveUncertain) text(dc,L"保存不确定",rect(sx+185,126,125,28),3,kAmber,DT_RIGHT|DT_SINGLELINE|DT_VCENTER);
    const int y=height_-244,leftw=width_-394;
    const int c1=static_cast<int>(leftw*.23), c2=static_cast<int>(leftw*.40);
    text(dc,L"数据吞吐",rect(40,y+10,c1-24,22),2,kMuted);
    text(dc,decimal(state_.megabytes_per_second)+L" MB/s",rect(40,y+35,c1-24,30),4,kText);
    text(dc,decimal(state_.group_hz)+L" 组/s   ·   "+decimal(state_.imu_hz,0)+L" IMU/s",rect(40,y+73,c1-24,22),3,kMuted);
    const int tx=24+c1;fill(dc,rect(tx-10,y+16,1,84),kLine);
    const auto now=steady_ns();
    const bool fresh=state_.time_valid&&state_.time_received_steady_ns&&now>=state_.time_received_steady_ns&&now-state_.time_received_steady_ns<3000000000ULL;
    const auto flags=state_.time.flags;
    const bool simulated=state_.simulated||(flags&usb::kTimeStatusSimulated);
    text(dc,L"授时状态 · "+std::wstring(fresh?L"状态新鲜":L"状态过期"),rect(tx+4,y+10,c2-20,22),2,kMuted);
    std::wstring time_label=simulated?L"模拟时间 · 不作为授时依据":!fresh?L"状态已过期 / 未收到":L"板端 "+format_utc_ns(state_.time.board_realtime_ns);
    text(dc,time_label,rect(tx+4,y+34,c2-24,24),2,simulated?kAmber:!fresh?kMuted:kBlue);
    std::wstring pps=!fresh?L"PPS —":(flags&usb::kTimeStatusPpsFresh)?L"PPS 新鲜":(flags&usb::kTimeStatusPpsSeen)?L"PPS 曾收到":L"PPS 未见";
    text(dc,pps+L" · "+(!fresh?L"RMC —":(flags&usb::kTimeStatusRmcFresh)?L"RMC 新鲜":L"RMC 过期"),rect(tx+4,y+59,c2-24,21),3,kMuted);
    text(dc,L"ntpd "+std::wstring(fresh&&(flags&usb::kTimeStatusNtpLocked)?L"已锁定":L"未锁定")+L" / 外部 "+std::wstring(fresh&&(flags&usb::kTimeStatusExternalLocked)?L"已锁定":L"未锁定"),rect(tx+4,y+82,c2-24,21),3,kMuted);
    const int ix=tx+c2;fill(dc,rect(ix-10,y+16,1,84),kLine);
    text(dc,L"IMU · 最近一帧",rect(ix+4,y+10,leftw-c1-c2-20,22),2,kMuted);
    std::wstring a=L"a  —",g=L"ω  —",temp=L"温度 —";
    if(state_.imu_valid) {
      const auto& imu=state_.imu;
      a=L"a  "+decimal(imu.accel_mps2[0],2)+L" / "+decimal(imu.accel_mps2[1],2)+L" / "+decimal(imu.accel_mps2[2],2)+L" m/s²";
      g=L"ω  "+decimal(imu.gyro_radps[0],3)+L" / "+decimal(imu.gyro_radps[1],3)+L" / "+decimal(imu.gyro_radps[2],3)+L" rad/s";
      temp=L"温度 "+decimal(imu.temperature_c)+L" °C";
    }
    text(dc,a,rect(ix+4,y+35,leftw-c1-c2-20,21),3,kText);text(dc,g,rect(ix+4,y+59,leftw-c1-c2-20,21),3,kText);text(dc,temp,rect(ix+4,y+82,leftw-c1-c2-20,21),3,kMuted);
    std::wstring status=ui_error_.empty()?state_.error.empty()?state_.status:state_.error:ui_error_;
    if(state_.recording.stopping) status=L"正在结束录制并写入 MP4 索引…";
    else if(!state_.recording.error.empty()) status=state_.recording.error;
    else if(state_.recording.active) status=L"录制中 · "+state_.recording.directory.wstring();
    text(dc,status,rect(40,height_-61,width_-615,24),2,(!ui_error_.empty()||!state_.error.empty()||!state_.recording.error.empty())?kRed:kMuted);
    std::wstring stats=L"解析 "+number(state_.parser_errors)+L"  序号 "+number(state_.sequence_errors)+L"  预览丢帧 "+number(state_.preview_dropped)+L"  录制丢帧 "+number(state_.recording.groups_dropped)+L" / IMU "+number(state_.recording.imu_dropped);
    text(dc,stats,rect(width_-610,height_-61,570,24),3,kMuted,DT_RIGHT|DT_SINGLELINE|DT_VCENTER);
    if(!state_.log.empty()) text(dc,state_.log.back(),rect(40,height_-37,width_-80,18),3,kMuted);
  }

  bool window_png(const std::filesystem::path& path) {
    RECT client{};GetClientRect(hwnd_,&client);
    const int w=client.right,h=client.bottom;
    HDC screen=GetDC(hwnd_), memory=CreateCompatibleDC(screen);
    BITMAPINFO bi{};bi.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);bi.bmiHeader.biWidth=w;bi.bmiHeader.biHeight=-h;
    bi.bmiHeader.biPlanes=1;bi.bmiHeader.biBitCount=32;bi.bmiHeader.biCompression=BI_RGB;
    void* pixels=nullptr;HBITMAP bitmap=CreateDIBSection(screen,&bi,DIB_RGB_COLORS,&pixels,nullptr,0);
    if(!bitmap||!pixels) { if(bitmap)DeleteObject(bitmap);DeleteDC(memory);ReleaseDC(hwnd_,screen);return false; }
    auto old=SelectObject(memory,bitmap);
    // Native EDIT/COMBOBOX rendering checks ancestor WS_VISIBLE even for
    // WM_PRINT. Setting the style alone does not show/activate the window.
    const LONG_PTR style=GetWindowLongPtrW(hwnd_,GWL_STYLE);
    const bool reveal_style=(style&WS_VISIBLE)==0;
    RECT original_position{};
    if(reveal_style) {
      GetWindowRect(hwnd_,&original_position);
      SetWindowPos(hwnd_,nullptr,-32000,-32000,0,0,SWP_NOSIZE|SWP_NOZORDER|SWP_NOACTIVATE);
      SetWindowLongPtrW(hwnd_,GWL_STYLE,style|WS_VISIBLE);
    }
    SendMessageW(hwnd_,WM_PRINTCLIENT,reinterpret_cast<WPARAM>(memory),PRF_CLIENT|PRF_ERASEBKGND);
    // WM_PRINT of a hidden parent is not reliable across DWM implementations.
    // Print each actual native child at its client position after painting the parent.
    for(const auto& [id,child]:controls_) {
      (void)id; RECT cr{};GetWindowRect(child,&cr);MapWindowPoints(nullptr,hwnd_,reinterpret_cast<POINT*>(&cr),2);
      int save=SaveDC(memory);SetViewportOrgEx(memory,cr.left,cr.top,nullptr);
      IntersectClipRect(memory,0,0,cr.right-cr.left,cr.bottom-cr.top);
      SendMessageW(child,WM_PRINT,reinterpret_cast<WPARAM>(memory),PRF_CLIENT|PRF_NONCLIENT|PRF_ERASEBKGND);
      SendMessageW(child,WM_PRINTCLIENT,reinterpret_cast<WPARAM>(memory),PRF_CLIENT|PRF_ERASEBKGND);
      RestoreDC(memory,save);
    }
    if(reveal_style) {
      SetWindowLongPtrW(hwnd_,GWL_STYLE,style);
      SetWindowPos(hwnd_,nullptr,original_position.left,original_position.top,0,0,SWP_NOSIZE|SWP_NOZORDER|SWP_NOACTIVATE);
    }
    BgraImage out;out.width=w;out.height=h;out.pixels.assign(static_cast<std::uint8_t*>(pixels),static_cast<std::uint8_t*>(pixels)+static_cast<size_t>(w)*h*4);
    for(size_t i=3;i<out.pixels.size();i+=4) out.pixels[i]=255;
    SelectObject(memory,old);DeleteObject(bitmap);DeleteDC(memory);ReleaseDC(hwnd_,screen);
    try { if(!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());save_bgra_png(out,path);return true; }
    catch(const std::exception& e) { ui_error_=L"窗口截图失败："+utf8_to_wide(e.what());return false; }
  }
  void finish_smoke(bool success,const std::wstring& reason) {
    std::error_code ec;std::filesystem::create_directories(options_.smoke_directory,ec);
    std::ofstream json(options_.smoke_directory/L"smoke-result.json",std::ios::binary);
    auto boolean=[](bool b){return b?"true":"false";};
    json << "{\n  \"success\": " << boolean(success) << ",\n  \"simulated\": true,\n"
      << "  \"connected_idle_verified\": " << boolean(smoke_idle_) << ",\n  \"streaming_verified\": " << boolean(smoke_stream_)
      << ",\n  \"recording_verified\": " << boolean(smoke_record_) << ",\n  \"stopped_verified\": " << boolean(smoke_stop_)
      << ",\n  \"window_png\": " << boolean(screenshot_done_) << ",\n  \"groups_written\": " << final_recording_.groups_written
      << ",\n  \"imu_written\": " << final_recording_.imu_written << ",\n  \"groups_dropped\": " << final_recording_.groups_dropped
      << ",\n  \"imu_dropped\": " << final_recording_.imu_dropped << ",\n  \"reason\": \"";
    const auto utf=wide_to_utf8(reason);
    for(unsigned char c:utf) { if(c=='"'||c=='\\')json << '\\' << c;else if(c>=32)json << c; }
    json << "\"\n}\n";json.close();
    result_=success?0:4;closing_=true;controller_.stop_recording();controller_.stop_capture();
    if(!state_.streaming&&!state_.recording.active&&!state_.busy) DestroyWindow(hwnd_);
  }
  void automatic(std::uint64_t now) {
    const bool smoke=!options_.smoke_directory.empty();
    if(closing_) return;
    if(!smoke) {
      if(options_.demo&&smoke_phase_==0&&!state_.connected&&!state_.busy) {
        for(const auto& d:devices_) if(d.simulated) {controller_.connect(d);smoke_phase_=1;phase_time_=now;break;}
      }
      if(!options_.screenshot.empty()&&!screenshot_done_&&now-began_>2000000000ULL&&!state_.busy) {
        screenshot_done_=window_png(options_.screenshot);result_=screenshot_done_?0:4;
        closing_=true;controller_.stop_recording();controller_.stop_capture();
        if(!state_.streaming&&!state_.recording.active) DestroyWindow(hwnd_);
      }
      return;
    }
    if(now-began_>45000000000ULL) { finish_smoke(false,L"45 秒验收超时："+state_.status+L" "+state_.error+L" "+state_.recording.error);return; }
    switch(smoke_phase_) {
      case 0:
        if(!state_.busy) for(const auto& d:devices_) if(d.simulated) {controller_.connect(d);smoke_phase_=1;phase_time_=now;break;}
        break;
      case 1:
        if(state_.connected&&state_.parameters_valid&&!state_.busy) {
          smoke_idle_=!state_.streaming&&state_.simulated&&IsWindowEnabled(control(Start))&&!IsWindowEnabled(control(Stop))&&!IsWindowEnabled(control(Record));
          if(!smoke_idle_){finish_smoke(false,L"连接未保持空闲、未标记模拟或按钮状态不正确");break;}
          smoke_phase_=2;SendMessageW(hwnd_,WM_COMMAND,MAKEWPARAM(Start,BN_CLICKED),reinterpret_cast<LPARAM>(control(Start)));
        } break;
      case 2:
        if(state_.streaming&&state_.latest_group&&!state_.busy&&std::all_of(state_.previews.begin(),state_.previews.end(),[](const auto& p){return p&&p->width&&p->height;})) {
          smoke_stream_=!IsWindowEnabled(control(Start))&&IsWindowEnabled(control(Stop))&&IsWindowEnabled(control(Record))&&!IsWindowEnabled(control(Stage));
          if(!smoke_stream_){finish_smoke(false,L"采集期间按钮状态不正确");break;}
          set(Folder,(options_.smoke_directory/L"recording").wstring());set(Bitrate,L"6");smoke_phase_=3;
          SendMessageW(hwnd_,WM_COMMAND,MAKEWPARAM(Record,BN_CLICKED),reinterpret_cast<LPARAM>(control(Record)));
        } break;
      case 3:
        if(state_.recording.active&&!state_.busy) {
          smoke_record_=IsWindowEnabled(control(EndRecord))&&!IsWindowEnabled(control(Record))&&!IsWindowEnabled(control(Folder));
          if(!smoke_record_){finish_smoke(false,L"录制期间按钮状态不正确");break;}
          controller_.screenshot(options_.smoke_directory/L"snapshot");phase_time_=now;smoke_phase_=4;
        } else if(!state_.recording.error.empty()) finish_smoke(false,L"录制启动失败："+state_.recording.error);
        break;
      case 4:
        if(now-phase_time_>3200000000ULL&&!state_.busy) {
          screenshot_done_=window_png(options_.screenshot.empty()?options_.smoke_directory/L"window.png":options_.screenshot);
          smoke_phase_=5;SendMessageW(hwnd_,WM_COMMAND,MAKEWPARAM(EndRecord,BN_CLICKED),reinterpret_cast<LPARAM>(control(EndRecord)));
        } break;
      case 5:
        if(!state_.recording.active&&!state_.recording.stopping&&!state_.busy) {
          final_recording_=state_.recording;smoke_phase_=6;
          SendMessageW(hwnd_,WM_COMMAND,MAKEWPARAM(Stop,BN_CLICKED),reinterpret_cast<LPARAM>(control(Stop)));
        } break;
      case 6:
        if(!state_.streaming&&!state_.busy) {
          smoke_stop_=IsWindowEnabled(control(Start))&&!IsWindowEnabled(control(Stop))&&!IsWindowEnabled(control(Record));int mp4=0,png=0,csv=0;
          std::error_code ec;
          for(std::filesystem::recursive_directory_iterator it(options_.smoke_directory,ec),end;!ec&&it!=end;it.increment(ec)) {
            if(!it->is_regular_file()||it->file_size(ec)==0)continue;auto ext=it->path().extension().wstring();
            if(ext==L".mp4")++mp4;else if(ext==L".png"&&it->path().filename()!=L"window.png")++png;else if(ext==L".csv")++csv;
          }
          const bool ok=smoke_stop_&&screenshot_done_&&mp4>=4&&png>=4&&csv>=1&&final_recording_.groups_written>0&&final_recording_.imu_written>0&&final_recording_.error.empty();
          finish_smoke(ok,ok?L"四路 MP4、IMU、同组 PNG、原生窗口渲染与停止均已验证":L"产物或写入计数不完整：MP4="+number(mp4)+L" PNG="+number(png)+L" CSV="+number(csv)+L" "+final_recording_.error);
        } break;
      default:break;
    }
  }

  static LRESULT CALLBACK proc(HWND hwnd,UINT message,WPARAM wp,LPARAM lp) {
    Window* self=reinterpret_cast<Window*>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
    if(message==WM_NCCREATE) { self=static_cast<Window*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);self->hwnd_=hwnd;SetWindowLongPtrW(hwnd,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self)); }
    if(!self) return DefWindowProcW(hwnd,message,wp,lp);
    switch(message) {
      case WM_CREATE:self->create();return 0;
      case WM_SIZE:if(!self->controls_.empty())self->layout();return 0;
      case WM_GETMINMAXINFO: {
        auto* m=reinterpret_cast<MINMAXINFO*>(lp);m->ptMinTrackSize.x=self->px(1180);m->ptMinTrackSize.y=self->px(700);return 0;
      }
      case WM_DPICHANGED: {
        self->dpi_=HIWORD(wp);self->fonts();auto* r=reinterpret_cast<RECT*>(lp);
        SetWindowPos(hwnd,nullptr,r->left,r->top,r->right-r->left,r->bottom-r->top,SWP_NOZORDER|SWP_NOACTIVATE);self->layout();return 0;
      }
      case WM_COMMAND:self->command(LOWORD(wp),HIWORD(wp));return 0;
      case WM_DRAWITEM:self->draw_button(*reinterpret_cast<DRAWITEMSTRUCT*>(lp));return TRUE;
      case WM_TIMER:case kNotify:self->update();return 0;
      case WM_ERASEBKGND:return 1;
      case WM_CTLCOLORBTN:case WM_CTLCOLORSTATIC:case WM_CTLCOLOREDIT: {
        HDC dc=reinterpret_cast<HDC>(wp);SetTextColor(dc,kText);SetBkColor(dc,kWhite);return reinterpret_cast<LRESULT>(self->edit_brush_);
      }
      case WM_PRINTCLIENT:self->paint(reinterpret_cast<HDC>(wp));return 0;
      case WM_PAINT: {
        PAINTSTRUCT ps{};HDC dc=BeginPaint(hwnd,&ps);RECT r{};GetClientRect(hwnd,&r);
        HDC buffer=CreateCompatibleDC(dc);HBITMAP b=CreateCompatibleBitmap(dc,std::max(1L,r.right),std::max(1L,r.bottom));auto old=SelectObject(buffer,b);
        self->paint(buffer);BitBlt(dc,0,0,r.right,r.bottom,buffer,0,0,SRCCOPY);SelectObject(buffer,old);DeleteObject(b);DeleteDC(buffer);EndPaint(hwnd,&ps);return 0;
      }
      case WM_CLOSE:self->closing_=true;self->controller_.stop_recording();self->controller_.stop_capture();self->update();return 0;
      case WM_DESTROY:self->controller_.set_notify({});KillTimer(hwnd,kTimer);PostQuitMessage(self->result_);return 0;
      default:return DefWindowProcW(hwnd,message,wp,lp);
    }
  }
};
}

int run_window(HINSTANCE instance,int show_command,const WindowOptions& options) {
  const HRESULT hr=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
  int result=0;{Window window(options);result=window.run(instance,show_command);}
  if(SUCCEEDED(hr))CoUninitialize();return result;
}
}
