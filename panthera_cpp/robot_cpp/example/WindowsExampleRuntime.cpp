// Linked into example executables only; no dependency on a launcher or Python.
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include <filesystem>
#include <iostream>
#include <cstdlib>
#include <string>
namespace {
void pauseOnExit(){std::cout<<"\n程序已结束，按 Enter 关闭窗口。"<<std::flush;std::string line;std::getline(std::cin,line);}
struct Runtime {
    Runtime(){
        SetConsoleCP(CP_UTF8);SetConsoleOutputCP(CP_UTF8);
        int argc=0;auto argv=CommandLineToArgvW(GetCommandLineW(),&argc);
        wchar_t module[32768];GetModuleFileNameW(nullptr,module,32768);
        auto executable=std::filesystem::path(module),folder=executable.parent_path();
        bool packaged=std::filesystem::exists(folder/"robot_param"/"Follower.yaml");
        if(argc==2&&std::wstring(argv[1])==L"--portable-check"){
            LocalFree(argv);
            std::cout<<"UTF-8 中文检查：机械臂、关节、位置、夹爪\n";
            std::cout<<"Configuration: "<<(folder/"robot_param"/"Follower.yaml").u8string()<<'\n';
            std::cout<<(packaged?"PASS: portable files found; no hardware opened\n":"FAIL: portable config missing\n");
            std::exit(packaged?0:1);
        }
        bool noArguments=argc==1;LocalFree(argv);
        if(packaged&&noArguments){
            std::filesystem::current_path(folder);
            DWORD processes[2];if(GetConsoleProcessList(processes,2)==1)std::atexit(pauseOnExit);
            auto name=executable.stem().wstring();
            bool readOnly=name==L"0_robot_get_state"||name==L"1_forward_kinematics_test"||name==L"1_inverse_kinematics_test"||name==L"motor_01_motor_get_status";
            if(!readOnly){
                int answer=MessageBoxW(GetConsoleWindow(),L"此例程会发送运动、力矩或标定指令。\n请确认机械臂周围空间已清空、配置正确。\n\n是否运行？",name.c_str(),MB_YESNO|MB_ICONWARNING|MB_DEFBUTTON2);
                if(answer!=IDYES)std::exit(0);
                _putenv_s("PANTHERA_INTERACTIVE_APPROVED","1");
            }
        }
    }
} runtime;
}
