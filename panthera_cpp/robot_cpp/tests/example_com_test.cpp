#include "example_com_options.hpp"
#include <algorithm>
void require(bool condition) { if (!condition) throw std::runtime_error("COM override test failed"); }
int main(int argc, char** argv) {
    try {
        require(argc == 3);
        using namespace panthera_example;
        require(parsePorts("5,com12") == std::vector<std::string>({"COM5", "COM12"}));
        for (const auto* invalid : {"", "COM0", "COM-1", "COM5,", "COM5,5", "COM5.exe", "COM5 COM6"}) {
            bool rejected = false;
            try { parsePorts(invalid); } catch (const std::invalid_argument&) { rejected = true; }
            require(rejected);
        }
        char a0[]="test", a1[]="--com", a2[]="5", a3[]="trajectory.jsonl", a4[]="--leader-com", a5[]="COM6";
        char* args[]={a0,a1,a2,a3,a4,a5,nullptr}; int count=6;
        require(arguments(count,args,true));
        require(count==2 && std::string(args[1])=="trajectory.jsonl" && args[2]==nullptr);
        const auto followerPath=config(argv[1]);
        const auto follower=YAML::LoadFile(followerPath);
        const auto followerMotor=YAML::LoadFile(follower["robot"]["param_file"].as<std::string>());
        require(followerMotor["robot"]["Serial_Ports"].as<std::vector<std::string>>()==std::vector<std::string>{"COM5"});
        require(std::filesystem::exists(std::filesystem::u8path(follower["urdf"]["file_path"].as<std::string>())));
        const auto leader=YAML::LoadFile(config(argv[1],true));
        const auto leaderMotor=YAML::LoadFile(leader["robot"]["param_file"].as<std::string>());
        require(leaderMotor["robot"]["Serial_Ports"][0].as<std::string>()=="COM6");
        const auto direct=YAML::LoadFile(config(argv[2]));
        require(direct["robot"]["Serial_Ports"][0].as<std::string>()=="COM5");
        auto original=YAML::LoadFile(argv[2]);
        original["robot"]["Serial_Ports"]=comPorts;
        require(YAML::Dump(original)==YAML::Dump(direct));
        comPorts.clear(); require(config(argv[1])==argv[1]);
        const auto temp=temporaryConfigs().directory;
        std::filesystem::remove_all(temp); // Created and owned solely by this test's TemporaryConfigs.
        std::cout << "PASS: COM normalization, invalid inputs, argv preservation, role separation, motor YAML and URDF paths\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
