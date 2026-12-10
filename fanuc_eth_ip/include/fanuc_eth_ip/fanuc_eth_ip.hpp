#include <memory>
#include <string>
#include <vector>

#include <EIPScanner/MessageRouter.h>
#include <EIPScanner/utils/Buffer.h>
#include <EIPScanner/utils/Logger.h>

using eipScanner::SessionInfo;
using eipScanner::MessageRouter;
using namespace eipScanner::cip;
using namespace eipScanner::utils;

enum RegisterEnum 
{
    MotionStatus  = 1, 
    DpmStatus       = 9,
    GripperMove     = 10, 
    GripperPos      = 11, 
    GripperVel      = 12, 
    GripperEff      = 13, 
    GripperActivate = 15,
    CollabActive    = 99,  
};

enum StatusEnum 
{
    Inactive    = 0,
    Ros         = 1,
    Dpm         = 2,
};

class fanuc_eth_ip
{
private:
    std::string ip_;
    std::shared_ptr< eipScanner::SessionInfo > si_;
    std::shared_ptr< eipScanner::MessageRouter > messageRouter_ = std::make_shared< eipScanner::MessageRouter >();
    // PR that ROS2.TP moves to while R[1]=1; must match the TP program on the controller.
    int cmd_pos_register_ = 2;

public:
    fanuc_eth_ip(std::string ip);
    ~fanuc_eth_ip();
    std::vector<double> get_current_joint_pos();
    std::vector<double> get_current_pose();
    int read_register(const int& reg);
    void write_register(const int val, const int reg = 1);
    // reg < 1: write to the command PR (cmd_pos_register_).
    void write_pos_register(const std::vector<double> j_vals, const int reg = -1);
    void set_cmd_pos_register(const int reg);
    int cmd_pos_register() const { return cmd_pos_register_; }
    bool write_DI(const Buffer buffer);
    bool write_flag(const bool val, const int pos);
    void activateDPM(const bool activate = true);
    void deactivateDPM();
    bool writeDPM(const std::vector<int> vals);
    bool writeDPMScaled(const std::vector<double> vals, const double scale = 0.01);
    void setCurrentPos();

};
