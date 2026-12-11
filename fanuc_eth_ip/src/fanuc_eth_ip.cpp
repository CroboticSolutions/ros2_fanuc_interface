#include <fanuc_eth_ip/fanuc_eth_ip.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>


namespace
{
// One CIP explicit request. Returns false (and logs) on an exception or a non-success
// status, so a refused write or a dropped connection is never silent.
bool cip_request(
  const std::shared_ptr<eipScanner::MessageRouter> & router,
  const std::shared_ptr<eipScanner::SessionInfo> & si, CipUsint service, const EPath & path,
  const std::vector<uint8_t> & data, std::vector<uint8_t> & out, const char * what)
{
  if (!si) {
    Logger(LogLevel::ERROR) << what << ": no EtherNet/IP session";
    return false;
  }
  try {
    auto response = data.empty() ? router->sendRequest(si, service, path)
                                 : router->sendRequest(si, service, path, data);
    if (response.getGeneralStatusCode() != GeneralStatusCodes::SUCCESS) {
      Logger(LogLevel::ERROR) << what << ": CIP general status 0x" << std::hex
                              << static_cast<int>(response.getGeneralStatusCode());
      return false;
    }
    out = response.getData();
    return true;
  } catch (const std::exception & e) {
    Logger(LogLevel::ERROR) << what << ": " << e.what();
    return false;
  }
}

std::vector<float> to_floats(const std::vector<uint8_t> & bytes)
{
  std::vector<float> full(bytes.size() / 4);
  for (size_t j = 0; j < full.size(); ++j) {
    std::memcpy(&full[j], bytes.data() + j * 4, sizeof(float));
  }
  return full;
}
}  // namespace

fanuc_eth_ip::fanuc_eth_ip(std::string ip)
{
  ip_ = ip;
  int port = 0xAF12;

  try
  {
    std::string msg = "Attempting connection with IP address " + ip_ + " : " + std::to_string(port);
    Logger(LogLevel::ERROR) << msg;
    si_.reset( new eipScanner::SessionInfo( ip_,  port) );
    connected_ = true;
  }
  catch(const std::exception& e)
  {
    si_.reset();
    connected_ = false;
    Logger(LogLevel::ERROR) << "\033[1;31m connection to " << ip_ << " not available: " << e.what() << "\033[0m";
    return;
  }

  Logger::setLogLevel(LogLevel::ERROR);
}

fanuc_eth_ip::~fanuc_eth_ip()
{
}

void fanuc_eth_ip::set_registers(const int flag_reg, const int target_pr)
{
  flag_reg_ = flag_reg;
  target_pr_ = target_pr;
}

// Current joint position (0x7E), radians, URDF convention (J3 relative to J2).
std::vector<double> fanuc_eth_ip::get_current_joint_pos()
{
  std::vector<uint8_t> bytes;
  if (!cip_request(messageRouter_, si_, ServiceCodes::GET_ATTRIBUTE_SINGLE, EPath(0x7E, 0x01, 0x01), {}, bytes, "CURJPOS")) {
    return {};
  }
  const auto full = to_floats(bytes);
  if (full.size() < 7) {
    Logger(LogLevel::ERROR) << "CURJPOS: short response (" << bytes.size() << " bytes)";
    return {};
  }
  std::vector<double> j_val(full.begin() + 1, full.begin() + 7);
  for (auto & v : j_val) {
    if (!std::isfinite(v)) {
      Logger(LogLevel::ERROR) << "CURJPOS: non-finite joint value";
      return {};
    }
    v *= M_PI / 180.0;
  }
  j_val.at(2) += j_val[1];
  return j_val;
}

// Current Cartesian position (0x7D): X, Y, Z [mm], W, P, R [deg] in the active frames.
std::vector<double> fanuc_eth_ip::get_current_pose()
{
  std::vector<uint8_t> bytes;
  if (!cip_request(messageRouter_, si_, ServiceCodes::GET_ATTRIBUTE_SINGLE, EPath(0x7D, 0x01, 0x01), {}, bytes, "CURPOS")) {
    return {};
  }
  const auto full = to_floats(bytes);
  if (full.size() < 7) {
    return {};
  }
  return std::vector<double>(full.begin() + 1, full.begin() + 7);
}

int fanuc_eth_ip::read_register(const int& reg)
{
  const int r = (reg < 1) ? flag_reg_ : reg;
  std::vector<uint8_t> bytes;
  if (!cip_request(messageRouter_, si_, ServiceCodes::GET_ATTRIBUTE_SINGLE, EPath(0x6B, 0x01, r), {}, bytes, "read R[]") ||
      bytes.size() < 4) {
    return -1;
  }
  int intValue;
  std::memcpy(&intValue, bytes.data(), sizeof(int));
  return intValue;
}

// WRITEs value on a REGULAR REGISTER
bool fanuc_eth_ip::write_register(const int val, const int reg)
{
  const int r = (reg < 1) ? flag_reg_ : reg;
  Buffer buffer;
  CipDint arg = val;
  buffer << arg;
  std::vector<uint8_t> out;
  return cip_request(messageRouter_, si_, ServiceCodes::SET_ATTRIBUTE_SINGLE, EPath(0x6B, 0x01, r), buffer.data(), out, "write R[]");
}

// WRITEs joint values (radians, URDF convention) on a POSITION REGISTER, joint representation.
// The header is written as 0: the controller stores it as "frames not set".
bool fanuc_eth_ip::write_pos_register(std::vector<double> j_vals, const int reg)
{
  if (j_vals.size() < 6) {
    Logger(LogLevel::ERROR) << "write PR[]: expected 6 joints, got " << j_vals.size();
    return false;
  }
  for (auto & v : j_vals) {
    if (!std::isfinite(v)) {
      Logger(LogLevel::ERROR) << "write PR[]: non-finite joint value, not written";
      return false;
    }
    v *= 180.0 / M_PI;
  }
  j_vals.at(2) -= j_vals[1];

  const int r = (reg < 1) ? target_pr_ : reg;
  Buffer buffer;
  buffer  << CipReal(  0.0  )
          << CipReal( static_cast<float>( j_vals[0] ) )
          << CipReal( static_cast<float>( j_vals[1] ) )
          << CipReal( static_cast<float>( j_vals[2] ) )
          << CipReal( static_cast<float>( j_vals[3] ) )
          << CipReal( static_cast<float>( j_vals[4] ) )
          << CipReal( static_cast<float>( j_vals[5] ) )
          << CipReal(  0.0  )
          << CipReal(  0.0  )
          << CipReal(  0.0  ) ;
  std::vector<uint8_t> out;
  return cip_request(messageRouter_, si_, ServiceCodes::SET_ATTRIBUTE_SINGLE, EPath(0x7C, 0x01, r), buffer.data(), out, "write PR[]");
}

// WRITEs value on Digital Inputs - 151+, mapped with the DPM, activate DPM
bool fanuc_eth_ip::write_DI(const Buffer buffer)
{
  // std::cout << "[fanuc_eth_ip::write_DI] buffer size: " << buffer.data().size() << std::endl;
  auto response2 = messageRouter_->sendRequest(si_, ServiceCodes::SET_ATTRIBUTE_SINGLE, EPath(0x04, 151, 0x03), buffer.data());
  return true;
}

// WRITE FLAG
bool fanuc_eth_ip::write_flag(const bool val, const int pos)
{
  Buffer buffer;

  buffer  << CipBool( true );

  auto response = messageRouter_->sendRequest(si_, ServiceCodes::SET_ATTRIBUTE_SINGLE, EPath(0x04, 0x342, 0x03), buffer.data());
  // auto response = messageRouter_->sendRequest(si_, ServiceCodes::GET_ATTRIBUTE_SINGLE, EPath(0x04, 0x342, 0x03));
  // auto response = messageRouter_->sendRequest(si_, ServiceCodes::GET_ATTRIBUTE_SINGLE, EPath(0x04, 0x321, 0x03), buffer.data());



  if (response.getGeneralStatusCode() == GeneralStatusCodes::SUCCESS) {
    Buffer buffer(response.getData());
    CipUint vendorId;
    buffer >> vendorId;

    Logger(LogLevel::ERROR) << "size  " << buffer.size();
    Logger(LogLevel::ERROR) << "response " << vendorId;
  } else {
    Logger(LogLevel::ERROR) << __LINE__ <<"We____ got error=0x" << std::hex << response.getGeneralStatusCode();
  }

std::vector<uint8_t> data = response.getData();
  for (auto d:data)
    Logger(LogLevel::ERROR) << __LINE__ <<"data" << d ;


  return true;
}
  
// write DPM values
// TODO:: multiply by the scaling value to make it ok with the dpm mm/rad
bool fanuc_eth_ip::writeDPM(const std::vector<int> vals)
{
  if(vals.size()!=6)
  {
    Logger(LogLevel::ERROR) << "expected vector of size 6! got: " << vals.size();
    return false;
  }   
  Buffer buffer;

  for(auto v:vals)
    buffer  << CipInt( v );
  buffer  << CipInt( 0 );
  write_DI(buffer);

  return true;
}
bool fanuc_eth_ip::writeDPMScaled(const std::vector<double> vals, const double scale)
{
  if(vals.size()!=6)
  {
    Logger(LogLevel::ERROR) << "expected vector of size 6! got: " << vals.size();
    return false;
  }

  std::vector<int> v(6);
  for (int i=0;i<vals.size();i++)
    v.at(i)=vals.at(i)/scale;

  writeDPM(v);

  return true;
}
// Activate DPM
void fanuc_eth_ip::activateDPM(const bool activate)
{
  setCurrentPos();
  
  if(activate)
    write_register(StatusEnum::Dpm);
  else
    write_register(StatusEnum::Ros);

  int act = (activate) ? 0 : 1;
  Buffer buffer;
  for(int i=0;i<6;i++)
    buffer  << CipInt( 0 );
  buffer  << CipInt( act );
  write_DI(buffer);
  write_register(act, RegisterEnum::DpmStatus);
  
    Logger(LogLevel::ERROR) << "\033[1;31m \n\n\n DPM activate: "<< act <<" \n\n\n\033[0m\n";

}
// Deactivate DPM
void fanuc_eth_ip::deactivateDPM(){activateDPM(false);}

bool fanuc_eth_ip::setCurrentPos()
{
  const auto j = get_current_joint_pos();
  if (j.empty()) {
    return false;
  }
  return write_pos_register(j);
}




