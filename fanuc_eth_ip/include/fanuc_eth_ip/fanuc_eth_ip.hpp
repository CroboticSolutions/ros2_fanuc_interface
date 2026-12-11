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
    // Run flag register of the TP program (R[1] on the CRX setup) and the PR it moves to.
    // Both are configurable because R[1] may already be in use on other controllers.
    int flag_reg_ = RegisterEnum::MotionStatus;
    int target_pr_ = 2;
    bool connected_ = false;

public:
    fanuc_eth_ip(std::string ip);
    ~fanuc_eth_ip();
    // false if the EtherNet/IP session could not be opened; nothing else may be called then.
    bool connected() const { return connected_; }
    void set_registers(const int flag_reg, const int target_pr);
    int flag_register() const { return flag_reg_; }
    int target_pr() const { return target_pr_; }
    // Empty vector on a failed or short response.
    std::vector<double> get_current_joint_pos();
    std::vector<double> get_current_pose();
    // -1 on a failed request.
    int read_register(const int& reg);
    // reg < 1 means the flag register / target PR set with set_registers().
    // Return false when the controller refuses the write.
    bool write_register(const int val, const int reg = -1);
    bool write_pos_register(const std::vector<double> j_vals, const int reg = -1);
    bool write_DI(const Buffer buffer);
    bool write_flag(const bool val, const int pos);
    void activateDPM(const bool activate = true);
    void deactivateDPM();
    bool writeDPM(const std::vector<int> vals);
    bool writeDPMScaled(const std::vector<double> vals, const double scale = 0.01);
    bool setCurrentPos();

};
