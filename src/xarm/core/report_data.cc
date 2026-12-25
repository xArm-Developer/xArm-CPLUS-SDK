/**
 * Software License Agreement (MIT License)
 * 
 * Copyright (c) 2022, UFACTORY, Inc.
 * 
 * All rights reserved.
 * 
 * @author Zhang <jimy92@163.com>
 * @author Vinman <vinman.wen@ufactory.cc> <vinman.cub@gmail.com>
 */

#include <stdlib.h>
#include <string.h>
#include "xarm/core/report_data.h"
#include "xarm/core/utils/log.h"

ReportDataDevelop::ReportDataDevelop(void) {
  runing_ = 0;
  mode_ = 0;
  cmdnum_ = 0;
  total_num_ = 0;

  memset(angle_, 0, sizeof(angle_));
  memset(pose_, 0, sizeof(pose_));
  memset(tau_, 0, sizeof(tau_));
}

ReportDataDevelop::~ReportDataDevelop(void) {}

int ReportDataDevelop::flush_data(unsigned char *rx_data) {
  unsigned char *data_fp = &rx_data[4];
  int sizeof_data = bin8_to_32(rx_data);
  if (sizeof_data < 87) { return -1; }

  total_num_ = bin8_to_32(data_fp);
  if (total_num_ != 87) { return -2; }

  runing_ = data_fp[4] & 0x0F;
  mode_ = data_fp[4] >> 4;
  cmdnum_ = bin8_to_16(&data_fp[5]);

  hex_to_nfp32(&data_fp[7], angle_, 7);
  hex_to_nfp32(&data_fp[35], pose_, 6);
  hex_to_nfp32(&data_fp[59], tau_, 7);
  return 0;
}

void ReportDataDevelop::print_data(void) {
  XARM_LOG_PURE("total  = %d\n", total_num_);
  XARM_LOG_PURE("runing = %d\n", runing_);
  XARM_LOG_PURE("mode   = %d\n", mode_);
  XARM_LOG_PURE("cmdnum = %d\n", cmdnum_);
  print_nvect("angle  = ", angle_, 7);
  print_nvect("pose   = ", pose_, 6);
  print_nvect("tau    = ", tau_, 7);
}



ReportDataNorm::ReportDataNorm(void) {
  runing_ = 0;
  mode_ = 0;
  cmdnum_ = 0;
  memset(angle_, 0, sizeof(angle_));
  memset(pose_, 0, sizeof(pose_));
  memset(tau_, 0, sizeof(tau_));

  mt_brake_ = 0;
  mt_able_ = 0;
  err_ = 0;
  war_ = 0;
  memset(tcp_offset_, 0, sizeof(tcp_offset_));
  memset(tcp_load_, 0, sizeof(tcp_load_));
  collis_sens_ = 0;
  teach_sens_ = 0;
  total_num_ = 0;
}

ReportDataNorm::~ReportDataNorm(void) {}

int ReportDataNorm::flush_data(unsigned char *rx_data) {
  unsigned char *data_fp = &rx_data[4];
  int sizeof_data = bin8_to_32(rx_data);
  if (sizeof_data < 133) {
    XARM_LOG_ERROR("sizeof_data = %d\n", sizeof_data);
    return -1;
  }

  total_num_ = bin8_to_32(data_fp);
  // 133: legacy bug, actuall total number (data part) is 145 bytes 
  if (total_num_ != 133 && total_num_ != 145) { 
    XARM_LOG_ERROR("total_num=%d, sizeof_data=%d\n", total_num_, sizeof_data);
    return -2; 
  }

  runing_ = data_fp[4] & 0x0F;
  mode_ = data_fp[4] >> 4;
  cmdnum_ = bin8_to_16(&data_fp[5]);
  hex_to_nfp32(&data_fp[7], angle_, 7);
  hex_to_nfp32(&data_fp[35], pose_, 6);
  hex_to_nfp32(&data_fp[59], tau_, 7);

  mt_brake_ = data_fp[87];
  mt_able_ = data_fp[88];
  err_ = data_fp[89];
  war_ = data_fp[90];

  hex_to_nfp32(&data_fp[91], tcp_offset_, 6);
  hex_to_nfp32(&data_fp[115], tcp_load_, 4);

  collis_sens_ = data_fp[131];
  teach_sens_ = data_fp[132];
  hex_to_nfp32(&data_fp[133], gravity_dir_, 3); // length is 12, not taken into account in legacy version.(before firmware v1.1)
  
  return 0;
}

void ReportDataNorm::print_data(void) {
  XARM_LOG_PURE("total   = %d\n", total_num_);
  XARM_LOG_PURE("runing  = %d\n", runing_);
  XARM_LOG_PURE("mode    = %d\n", mode_);
  XARM_LOG_PURE("cmdnum  = %d\n", cmdnum_);
  print_nvect("angle   = ", angle_, 7);
  print_nvect("pose    = ", pose_, 6);
  print_nvect("tau     = ", tau_, 7);


  XARM_LOG_PURE("mode    = %d\n", mode_);
  XARM_LOG_PURE("mt_brake= %x\n", mt_brake_);
  XARM_LOG_PURE("mt_able = %x\n", mt_able_);
  XARM_LOG_PURE("err&war = %d %d\n", err_, war_);
  print_nvect("tcp_off = ", tcp_offset_, 6);
  print_nvect("tap_load= ", tcp_load_, 4);
  XARM_LOG_PURE("coll_sen= %d\n", collis_sens_);
  XARM_LOG_PURE("teac_sen= %d\n", teach_sens_);
  print_nvect("gravity_dir_= ", gravity_dir_, 3);
}



ReportDataRich::ReportDataRich(void) {
  runing_ = 0;
  mode_ = 0;
  cmdnum_ = 0;
  memset(angle_, 0, sizeof(angle_));
  memset(pose_, 0, sizeof(pose_));
  memset(tau_, 0, sizeof(tau_));

  mt_brake_ = 0;
  mt_able_ = 0;
  err_ = 0;
  war_ = 0;
  memset(tcp_offset_, 0, sizeof(tcp_offset_));
  memset(tcp_load_, 0, sizeof(tcp_load_));
  collis_sens_ = 0;
  teach_sens_ = 0;

  total_num_ = 0;
}

ReportDataRich::~ReportDataRich(void) {}

int ReportDataRich::flush_data(unsigned char *rx_data) {
  unsigned char *data_fp = &rx_data[4];
  int sizeof_data = bin8_to_32(rx_data);
  if (sizeof_data < 233) {
    XARM_LOG_ERROR("sizeof_data = %d\n", sizeof_data);
    return -1;
  }

  total_num_ = bin8_to_32(data_fp);
  if (total_num_ != 233) { return -2; }

  runing_ = data_fp[4] & 0x0F;
  mode_ = data_fp[4] >> 4;
  cmdnum_ = bin8_to_16(&data_fp[5]);
  hex_to_nfp32(&data_fp[7], angle_, 7);
  hex_to_nfp32(&data_fp[35], pose_, 6);
  hex_to_nfp32(&data_fp[59], tau_, 7);

  mt_brake_ = data_fp[87];
  mt_able_ = data_fp[88];
  err_ = data_fp[89];
  war_ = data_fp[90];
  hex_to_nfp32(&data_fp[91], tcp_offset_, 6);
  hex_to_nfp32(&data_fp[115], tcp_load_, 4);
  collis_sens_ = data_fp[131];
  teach_sens_ = data_fp[132];
  hex_to_nfp32(&data_fp[133], gravity_dir_, 3);

  arm_type_ = data_fp[145];
  axis_num_ = data_fp[146];
  master_id_ = data_fp[147];
  slave_id_ = data_fp[148];
  motor_tid_ = data_fp[149];
  motor_fid_ = data_fp[150];
  memcpy(versions_, &data_fp[151], 30);

  hex_to_nfp32(&data_fp[181], trs_msg_, 5);
  trs_jerk_ = trs_msg_[0];
  trs_accmin_ = trs_msg_[1];
  trs_accmax_ = trs_msg_[2];
  trs_velomin_ = trs_msg_[3];
  trs_velomax_ = trs_msg_[4];

  hex_to_nfp32(&data_fp[201], p2p_msg_, 5);
  p2p_jerk_ = p2p_msg_[0];
  p2p_accmin_ = p2p_msg_[1];
  p2p_accmax_ = p2p_msg_[2];
  p2p_velomin_ = p2p_msg_[3];
  p2p_velomax_ = p2p_msg_[4];

  hex_to_nfp32(&data_fp[221], rot_msg_, 2);
  rot_jerk_ = rot_msg_[0];
  rot_accmax_ = rot_msg_[1];

  for (int i = 0; i < 16; i++) { sv3msg_[i] = data_fp[229 + i]; }

  return 0;
}

void ReportDataRich::print_data(void) {
  XARM_LOG_PURE("versions= %s\n", versions_);
  XARM_LOG_PURE("total   = %d\n", total_num_);
  XARM_LOG_PURE("runing  = %d\n", runing_);
  XARM_LOG_PURE("mode    = %d\n", mode_);
  XARM_LOG_PURE("cmdnum  = %d\n", cmdnum_);
  print_nvect("angle   = ", angle_, 7);
  print_nvect("pose    = ", pose_, 6);
  print_nvect("tau     = ", tau_, 7);

  XARM_LOG_PURE("mode    = %d\n", mode_);
  XARM_LOG_PURE("mt_brake= %x\n", mt_brake_);
  XARM_LOG_PURE("mt_able = %x\n", mt_able_);
  XARM_LOG_PURE("err&war = %d %d\n", err_, war_);
  print_nvect("tcp_off = ", tcp_offset_, 6);
  print_nvect("tap_load= ", tcp_load_, 4);
  XARM_LOG_PURE("coll_sen= %d\n", collis_sens_);
  XARM_LOG_PURE("teac_sen= %d\n", teach_sens_);
  print_nvect("gravity_dir_= ", gravity_dir_, 3);

  XARM_LOG_PURE("xarm_type = %d(axis%d)\n", arm_type_, axis_num_);
  XARM_LOG_PURE("xarm_msid = 0x%X 0x%X\n", master_id_, slave_id_);
  XARM_LOG_PURE("motor_tfid = 0x%X 0x%X\n", motor_tid_, motor_fid_);

  print_nvect("trs_msg = ", trs_msg_, 5);
  print_nvect("p2p_msg = ", p2p_msg_, 5);
  print_nvect("ros_msg = ", rot_msg_, 2);

  XARM_LOG_PURE("ID   Status  ErrorCode\n");
  for (int i = 0; i < 8; i++) {
    XARM_LOG_PURE("%d      %d        0x%X\n", i + 1, sv3msg_[i * 2],
           sv3msg_[i * 2 + 1]);
  }
}



XArmReportData::XArmReportData(std::string report_type_)
{
  report_type = report_type_;
  total_num = 0;
  // common report data
  state = 4;
  mode = 0;
  cmdnum = 0;
  memset(angle, 0, sizeof(angle));
  memset(pose, 0, sizeof(pose));
  memset(tau, 0, sizeof(tau));
  
  // normal/rich report data
  mt_brake = 0;
  mt_able = 0;
  err = 0;
  war = 0;
  memset(tcp_offset, 0, sizeof(tcp_offset));
  memset(tcp_load, 0, sizeof(tcp_load));
  collis_sens = 0;
  teach_sens = 0;
  memset(gravity_dir, 0, sizeof(gravity_dir));

  // rich report data
  arm_type = 0;
  axis_num = 0;
  master_id = 0;
  slave_id = 0;
  motor_tid = 0;
  motor_fid = 0;
  memset(versions, 0, sizeof(versions));
  trs_jerk = 0;
  trs_accmin = 0;
  trs_accmax = 0;
  trs_velomin = 0;
  trs_velomax = 0;
  p2p_jerk = 0;
  p2p_accmin = 0;
  p2p_accmax = 0;
  p2p_velomin = 0;
  p2p_velomax = 0;
  rot_jerk = 0;
  rot_accmax = 0;
  memset(sv3msg, 0, sizeof(sv3msg));
  memset(trs_msg_, 0, sizeof(trs_msg_));
  memset(p2p_msg_, 0, sizeof(p2p_msg_));
  memset(rot_msg_, 0, sizeof(rot_msg_));

  memset(temperatures, 0, sizeof(temperatures));
  rt_tcp_spd = 0;
  memset(rt_joint_spds, 0, sizeof(rt_joint_spds));
  count = 0;
  memset(world_offset, 0, sizeof(world_offset));
  memset(gpio_reset_conf, 0, sizeof(gpio_reset_conf));
  simulation_mode = 0;
  collision_detection = 0;
  collision_tool_type = 0;
  memset(collision_model_params, 0, sizeof(collision_model_params));
  memset(voltages, 0, sizeof(voltages));
  memset(currents, 0, sizeof(currents));
  
  cgpio_state = 0;
  cgpio_code = 0;
  memset(cgpio_input_digitals, 0, sizeof(cgpio_input_digitals));
  memset(cgpio_output_digitals, 0, sizeof(cgpio_output_digitals));
  memset(cgpio_input_analogs, 0, sizeof(cgpio_input_analogs));
  memset(cgpio_output_analogs, 0, sizeof(cgpio_output_analogs));
  memset(cgpio_input_conf, 0, sizeof(cgpio_input_conf));
  memset(cgpio_output_conf, 0, sizeof(cgpio_output_conf));

  memset(ft_ext_force, 0, sizeof(ft_ext_force));
  memset(ft_raw_force, 0, sizeof(ft_raw_force));

  iden_progress = 0;

  memset(pose_aa, 0, sizeof(pose_aa));

  configuration_switch = 0;
  is_reduced_mode = false;
  memset(reduced_tcp_boundary, 0, sizeof(reduced_tcp_boundary));
  reduced_max_tcp_speed = 0.0f;
  reduced_max_joint_spped = 0.0f;
  memset(reduced_joint_limits, 0, sizeof(reduced_joint_limits));
  is_fence_mode = false;
  is_collision_rebound = false;
  cgpio_alarm_code = 0;
  status_switch = 0;
  monitor_device_type = 0;
  monitor_device_state = 0;
  monitor_device_pos = 0;
  monitor_device_speed = 0;
  monitor_device_current = 0;

  // debug_data = nullptr;
  debug_size = 0;
}

XArmReportData::~XArmReportData(void) {}

int XArmReportData::__flush_common_data(unsigned char *rx_data)
{
  int ret = __check_common_data(rx_data);
  if (ret != 0) return ret;

  data_fp = &rx_data[4];
  total_num = bin8_to_32(data_fp);
  state = data_fp[4] & 0x0F;
  mode = data_fp[4] >> 4;
  cmdnum = bin8_to_16(&data_fp[5]);
  hex_to_nfp32(&data_fp[7], angle, 7);
  hex_to_nfp32(&data_fp[35], pose, 6);
  hex_to_nfp32(&data_fp[59], tau, 7);
  return 0;
}
void XArmReportData::__print_common_data(void)
{
  XARM_LOG_PURE("total = %d\n", total_num);
  XARM_LOG_PURE("state = %d, mode = %d, cmdnum = %d\n", state, mode, cmdnum);
  print_nvect("pose    = ", pose, 6);
  print_nvect("angle   = ", angle, 7);
  print_nvect("tau     = ", tau, 7);
}

void XArmReportData::__flush_debug_data(int since_size) {
  if (total_num > since_size) {
    debug_size = total_num - since_size;
    debug_data.assign(&data_fp[since_size], (&data_fp[since_size] + debug_size));
    // if (debug_data == nullptr) {
    //   debug_data = new unsigned char[debug_size];
    // }
    // memcpy(debug_data, &data_fp[since_size], debug_size);
  }
}

int XArmReportData::_flush_dev_data(unsigned char *rx_data) {
  int ret = __flush_common_data(rx_data);
  if (ret != 0) return ret;
  if (total_num >= 135) {
    // FT_SENSOR
    hex_to_nfp32(&data_fp[87], ft_ext_force, 6);
    hex_to_nfp32(&data_fp[111], ft_raw_force, 6);
  }
  __flush_debug_data(135);
  return ret;
}
void XArmReportData::_print_dev_data(void) 
{
  __print_common_data();
  if (total_num >= 135) {
    print_nvect("ft_ext_force = ", ft_ext_force, 6);
    print_nvect("ft_raw_force = ", ft_raw_force, 6);
  }
}

int XArmReportData::_flush_normal_data(unsigned char *rx_data)
{
  int ret = _check_normal_data(rx_data);
  if (ret != 0) return ret;
  ret = __flush_common_data(rx_data);
  mt_brake = data_fp[87];
  mt_able = data_fp[88];
  err = data_fp[89];
  war = data_fp[90];
  hex_to_nfp32(&data_fp[91], tcp_offset, 6);
  hex_to_nfp32(&data_fp[115], tcp_load, 4);
  collis_sens = data_fp[131];
  teach_sens = data_fp[132];
  hex_to_nfp32(&data_fp[133], gravity_dir, 3);
  __flush_debug_data(145);
  return ret;
}
void XArmReportData::_print_normal_data(void)
{
  __print_common_data();
  XARM_LOG_PURE("mt_brake = 0x%X, mt_able = 0x%X\n", mt_brake, mt_able);
  XARM_LOG_PURE("error = %d, warn = %d\n", err, war);
  XARM_LOG_PURE("coll_sen = %d, teach_sen = %d\n", collis_sens, teach_sens);
  print_nvect("tcp_load = ", tcp_load, 4);
  print_nvect("tcp_offset = ", tcp_offset, 6);
  print_nvect("gravity_dir= ", gravity_dir, 3);
}

int XArmReportData::_flush_rich_data(unsigned char *rx_data)
{
  int ret = _check_rich_data(rx_data);
  if (ret != 0) return ret;
  ret = _flush_normal_data(rx_data);
  arm_type = data_fp[145];
  axis_num = data_fp[146];
  master_id = data_fp[147];
  slave_id = data_fp[148];
  motor_tid = data_fp[149];
  motor_fid = data_fp[150];
  memcpy(versions, &data_fp[151], 30);

  hex_to_nfp32(&data_fp[181], trs_msg_, 5);
  trs_jerk = trs_msg_[0];
  trs_accmin = trs_msg_[1];
  trs_accmax = trs_msg_[2];
  trs_velomin = trs_msg_[3];
  trs_velomax = trs_msg_[4];

  hex_to_nfp32(&data_fp[201], p2p_msg_, 5);
  p2p_jerk = p2p_msg_[0];
  p2p_accmin = p2p_msg_[1];
  p2p_accmax = p2p_msg_[2];
  p2p_velomin = p2p_msg_[3];
  p2p_velomax = p2p_msg_[4];

  hex_to_nfp32(&data_fp[221], rot_msg_, 2);
  rot_jerk = rot_msg_[0];
  rot_accmax = rot_msg_[1];

  for (int i = 0; i < 16; i++) { sv3msg[i] = data_fp[229 + i]; }

  if (total_num >= 252) {
    for (int i = 0; i < 7; i++) { temperatures[i] = (char)data_fp[245 + i]; }
  }
  if (total_num >= 284) {
    float tcp_spd[1];
    hex_to_nfp32(&data_fp[252], tcp_spd, 1);
    rt_tcp_spd = tcp_spd[0];
    hex_to_nfp32(&data_fp[256], rt_joint_spds, 7);
  }
  if (total_num >= 288) {
    count = bin8_to_32(&data_fp[284]);
  }
  if (total_num >= 312) {
    hex_to_nfp32(&data_fp[288], world_offset, 6);
  }
  if (total_num >= 314) {
    gpio_reset_conf[0] = data_fp[312];
    gpio_reset_conf[1] = data_fp[313];
  }
  if (total_num >= 417) {
    simulation_mode = data_fp[314];
    collision_detection = data_fp[315];
    collision_tool_type = data_fp[316];
    hex_to_nfp32(&data_fp[317], collision_model_params, 6);
    for (int i = 0; i < 7; i++) { voltages[i] = (float)bin8_to_16(&data_fp[341 + 2 * i]) / 100; }
    hex_to_nfp32(&data_fp[355], currents, 7);
    
    cgpio_state = data_fp[383];
    cgpio_code = data_fp[384];
    cgpio_input_digitals[0] = bin8_to_16(&data_fp[385]);
    cgpio_input_digitals[1] = bin8_to_16(&data_fp[387]);
    cgpio_output_digitals[0] = bin8_to_16(&data_fp[389]);
    cgpio_output_digitals[1] = bin8_to_16(&data_fp[391]);
    cgpio_input_analogs[0] = (float)(bin8_to_16(&data_fp[393])) / 4095 * 10;
    cgpio_input_analogs[1] = (float)(bin8_to_16(&data_fp[395])) / 4095 * 10;
    cgpio_output_analogs[0] = (float)(bin8_to_16(&data_fp[397])) / 4095 * 10;
    cgpio_output_analogs[1] = (float)(bin8_to_16(&data_fp[399])) / 4095 * 10;

    for (int i = 0; i < 8; i++) {
      cgpio_input_conf[i] = data_fp[401 + i];
      cgpio_output_conf[i] = data_fp[409 + i];
    };
    if (total_num >= 433) {
      for (int i = 0; i < 8; i++) {
        cgpio_input_conf[i+8] = data_fp[417 + i];
        cgpio_output_conf[i+8] = data_fp[425 + i];
      };
    }

    if (total_num >= 481) {
      // FT_SENSOR
      hex_to_nfp32(&data_fp[433], ft_ext_force, 6);
      hex_to_nfp32(&data_fp[457], ft_raw_force, 6);
    }
    if (total_num >= 482) {
      iden_progress = data_fp[481];
    }
    if (total_num >= 494) {
      memcpy(pose_aa, pose, sizeof(float) * 3);
      hex_to_nfp32(&data_fp[482], &pose_aa[3], 3);
    }
    if (total_num >= 495) {
      configuration_switch = data_fp[494];
    }
    if (total_num >= 574) {
      is_reduced_mode = data_fp[495] == 1;
      bin8_to_ns16(&data_fp[496], reduced_tcp_boundary, 6);
      reduced_max_tcp_speed = hex_to_fp32(&data_fp[508]);
      reduced_max_joint_spped = hex_to_fp32(&data_fp[512]);
      hex_to_nfp32(&data_fp[516], reduced_joint_limits, 14);
      is_fence_mode = data_fp[572] == 1;
      is_collision_rebound = data_fp[573] == 1;
    }
    if (total_num >= 587) {
      cgpio_alarm_code = bin8_to_32(&data_fp[574]);
      status_switch = data_fp[578];
      monitor_device_type = data_fp[579];
      monitor_device_state = data_fp[580];
      monitor_device_pos = bin8_to_s16(&data_fp[581]);
      monitor_device_speed = bin8_to_s16(&data_fp[583]);
      monitor_device_current = bin8_to_s16(&data_fp[585]);
    }

    __flush_debug_data(587);
  }
  return ret;
}
void XArmReportData::_print_rich_data(void)
{
  _print_normal_data();
  XARM_LOG_PURE("xarm_axis = %d, xarm_type = %d\n", axis_num, arm_type);
  XARM_LOG_PURE("master_id = 0x%X, slave_id = 0x%X\n", master_id, slave_id);
  XARM_LOG_PURE("motor_tid = 0x%X, motor_fid = 0x%X\n", motor_tid, motor_fid);

  XARM_LOG_PURE("versions = %.30s\n", versions);
  
  print_nvect("trs_msg = ", trs_msg_, 5);
  print_nvect("p2p_msg = ", p2p_msg_, 5);
  print_nvect("ros_msg = ", rot_msg_, 2);

  XARM_LOG_PURE("ID   State  ErrorCode\n");
  for (int i = 0; i < 8; i++) {
    XARM_LOG_PURE("%d      %d        0x%X\n", i + 1, sv3msg[i * 2], sv3msg[i * 2 + 1]);
  }

  if (total_num >= 252) {
    print_nvect("temperatures: ", temperatures, 7);
  }
  if (total_num >= 284) {
    XARM_LOG_PURE("realtime_tcp_speed: %f\n", rt_tcp_spd);
    print_nvect("realtime_joint_speed: ", rt_joint_spds, 7);
  }
  if (total_num >= 288) {
    XARM_LOG_PURE("counter_val: %d\n", count);
  }
  if (total_num >= 312) {
    print_nvect("world_offset: ", world_offset, 6);
  }
  if (total_num >= 314) {
    XARM_LOG_PURE("gpio_reset_conf: [ %d, %d ]\n", gpio_reset_conf[0], gpio_reset_conf[1]);
  }
  if (total_num >= 417) {
    XARM_LOG_PURE("simulation_mode: %d\n", simulation_mode);
    XARM_LOG_PURE("collision_detection: %d\n", collision_detection);
    XARM_LOG_PURE("collision_tool_type: %d\n", collision_tool_type);
    print_nvect("collision_model_params: ", collision_model_params, 6);
    print_nvect("voltages: ", voltages, 7);
    print_nvect("currents: ", currents, 7);

    XARM_LOG_PURE("cgpio_state: %d, cgpio_code = %d\n", cgpio_state, cgpio_code);
    // XARM_LOG_PURE("cgpio_input_digitals: [ %d, %d ]\n", cgpio_input_digitals[0], cgpio_input_digitals[1]);
    // XARM_LOG_PURE("cgpio_output_digitals: [ %d, %d ]\n", cgpio_output_digitals[0], cgpio_output_digitals[1]);
    // XARM_LOG_PURE("cgpio_input_analogs: [ %f, %f ]\n", cgpio_input_analogs[0], cgpio_input_analogs[1]);
    // XARM_LOG_PURE("cgpio_output_analogs: [ %f, %f ]\n", cgpio_output_analogs[0], cgpio_output_analogs[1]);
    // print_nvect("cgpio_input_conf: ", cgpio_input_conf, total_num >= 433 ? 16 : 8);
    // print_nvect("cgpio_output_conf: ", cgpio_output_conf, total_num >= 433 ? 16 : 8);
    XARM_LOG_PURE("CGPIO_INPUT: \n");
      XARM_LOG_PURE("    [CI] ");
      for (int i = 0; i < 8; ++i) { XARM_LOG_PURE("CI%d=%d, ", i, (cgpio_input_digitals[1] >> i) & 0x0001); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [DI] ");
      for (int i = 8; i < 16; ++i) { XARM_LOG_PURE("DI%d=%d, ", i-8, (cgpio_input_digitals[1] >> i) & 0x0001); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [AI] AI0=%f, AI1=%f\n", cgpio_input_analogs[0], cgpio_input_analogs[1]);
    XARM_LOG_PURE("CGPIO_OUTPUT: \n");
      XARM_LOG_PURE("    [CO] ");
      for (int i = 0; i < 8; ++i) { XARM_LOG_PURE("CO%d=%d, ", i, (cgpio_output_digitals[1] >> i) & 0x0001); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [DO] ");
      for (int i = 8; i < 16; ++i) { XARM_LOG_PURE("DO%d=%d, ", i-8, (cgpio_output_digitals[1] >> i) & 0x0001); }
      XARM_LOG_PURE("\n");
    
      XARM_LOG_PURE("    [AO] AO0=%f, AO1=%f\n", cgpio_output_analogs[0], cgpio_output_analogs[1]);
    XARM_LOG_PURE("CGPIO_CONF: \n");
      XARM_LOG_PURE("    [CI] ");
      for (int i = 0; i < 8; ++i) { XARM_LOG_PURE("CI%d=%d, ", i, cgpio_input_conf[i]); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [DI] ");
        for (int i = 8; i < 16; ++i) { XARM_LOG_PURE("DI%d=%d, ", i-8, cgpio_input_conf[i]); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [CO] ");
        for (int i = 0; i < 8; ++i) { XARM_LOG_PURE("CO%d=%d, ", i, cgpio_output_conf[i]); }
      XARM_LOG_PURE("\n");
      XARM_LOG_PURE("    [DO] ");
        for (int i = 8; i < 16; ++i) { XARM_LOG_PURE("DO%d=%d, ", i-8, cgpio_output_conf[i]); }
      XARM_LOG_PURE("\n");
  }
  if (total_num >= 481) {
    print_nvect("ft_ext_force = ", ft_ext_force, 6);
    print_nvect("ft_raw_force = ", ft_raw_force, 6);
  }
}

int XArmReportData::flush_data(unsigned char *rx_data)
{
  if (report_type == "dev") {
    return _flush_dev_data(rx_data);
  }
  else if (report_type == "rich") {
    return _flush_rich_data(rx_data);
  }
  else {
    return _flush_normal_data(rx_data);
  }
}

void XArmReportData::print_data(void)
{
  if (report_type == "dev") {
    _print_dev_data();
  }
  else if (report_type == "rich") {
    _print_rich_data();
  }
  else {
    _print_normal_data();
  }
}

int XArmReportData::__check_common_data(unsigned char *rx_data)
{
  if (bin8_to_32(rx_data) < 87) return -1;
  if (bin8_to_32(&rx_data[4]) < 87) return -1;
  // the self-declared data length must not exceed the actual received frame
  // length (queue node prefix), otherwise the parser would read stale bytes
  // of the previous frame. Note: transitional firmware legitimately declares
  // 233 while the frame is 245, so only "declared > actual" is rejected.
  if (bin8_to_32(&rx_data[4]) > bin8_to_32(rx_data)) return -1;
  return 0;
}

int XArmReportData::_check_dev_data(unsigned char *rx_data)
{
  return __check_common_data(rx_data);
}

int XArmReportData::_check_normal_data(unsigned char *rx_data)
{
  int ret = __check_common_data(rx_data);
  if (ret != 0) return ret;
  if (bin8_to_32(&rx_data[4]) < 133) return -2;
  if (rx_data[131+4] < 0 || rx_data[131+4] > 6 || rx_data[132+4] < 0 || rx_data[132+4] > 6) {
    XARM_LOG_ERROR("DataException, collis_sens=%d, teach_sens=%d\n", rx_data[131+4], rx_data[132+4]);
    return 1;
  }
  return 0;
}

int XArmReportData::_check_rich_data(unsigned char *rx_data)
{
  int ret = _check_normal_data(rx_data);
  if (ret != 0) return ret;
  int actual_size = bin8_to_32(rx_data);
  int declared_size = bin8_to_32(&rx_data[4]);
  if (actual_size < 245) return -3;
  // transitional firmware declares 233 while actually sending 245 bytes
  if (declared_size < 245 && declared_size != 233) return -3;
  return 0;
}

int XArmReportData::check_data(unsigned char *rx_data)
{
  if (report_type == "dev") {
    return _check_dev_data(rx_data);
  }
  else if (report_type == "rich") {
    return _check_rich_data(rx_data);
  }
  else {
    return _check_normal_data(rx_data);
  }
}

int XArmReportData::__flush_common_data(XArmReportData *report_data_ptr)
{
  // dev/normal/rich report data
  state = report_data_ptr->state;
  mode = report_data_ptr->mode;
  cmdnum = report_data_ptr->cmdnum;
  memcpy(angle, report_data_ptr->angle, sizeof(float) * 7);
  memcpy(pose, report_data_ptr->pose, sizeof(float) * 6);
  memcpy(tau, report_data_ptr->tau, sizeof(float) * 7);
  return 0;
}

int XArmReportData::_flush_dev_data(XArmReportData *report_data_ptr)
{
  int ret = __flush_common_data(report_data_ptr);
  memcpy(ft_ext_force, report_data_ptr->ft_ext_force, sizeof(float) * 6);
  memcpy(ft_raw_force, report_data_ptr->ft_raw_force, sizeof(float) * 6);
  return ret;
}

int XArmReportData::_flush_normal_data(XArmReportData *report_data_ptr)
{
  int ret = __flush_common_data(report_data_ptr);
  mt_brake = report_data_ptr->mt_brake;
  mt_able = report_data_ptr->mt_able;
  err = report_data_ptr->err;
  war = report_data_ptr->war;
  memcpy(tcp_offset, report_data_ptr->tcp_offset, sizeof(float) * 6);
  memcpy(tcp_load, report_data_ptr->tcp_load, sizeof(float) * 4);
  collis_sens = report_data_ptr->collis_sens;
  teach_sens = report_data_ptr->teach_sens;
  memcpy(gravity_dir, report_data_ptr->gravity_dir, sizeof(float) * 3);
  return ret;
}

int XArmReportData::_flush_rich_data(XArmReportData *report_data_ptr)
{
  int ret = _flush_normal_data(report_data_ptr);
  arm_type = report_data_ptr->arm_type;
  axis_num = report_data_ptr->axis_num;
  master_id = report_data_ptr->master_id;
  slave_id = report_data_ptr->slave_id;
  motor_tid = report_data_ptr->motor_tid;
  motor_fid = report_data_ptr->motor_fid;
  memcpy(versions, report_data_ptr->versions, 30);
  trs_jerk = report_data_ptr->trs_jerk;
  trs_accmin = report_data_ptr->trs_accmin;
  trs_accmax = report_data_ptr->trs_accmax;
  trs_velomin = report_data_ptr->trs_velomin;
  trs_velomax = report_data_ptr->trs_velomax;
  p2p_jerk = report_data_ptr->p2p_jerk;
  p2p_accmin = report_data_ptr->p2p_accmin;
  p2p_accmax = report_data_ptr->p2p_accmax;
  p2p_velomin = report_data_ptr->p2p_velomin;
  p2p_velomax = report_data_ptr->p2p_velomax;
  rot_jerk = report_data_ptr->rot_jerk;
  rot_accmax = report_data_ptr->rot_accmax;
  memcpy(sv3msg, report_data_ptr->sv3msg, sizeof(sv3msg));

  memcpy(temperatures, report_data_ptr->temperatures, sizeof(int) * 7);
  rt_tcp_spd = report_data_ptr->rt_tcp_spd;
  memcpy(rt_joint_spds, report_data_ptr->rt_joint_spds, sizeof(float) * 7);
  count = report_data_ptr->count;
  memcpy(world_offset, report_data_ptr->world_offset, sizeof(float) * 6);
  memcpy(gpio_reset_conf, report_data_ptr->gpio_reset_conf, sizeof(int) * 2);
  simulation_mode = report_data_ptr->simulation_mode;
  collision_detection = report_data_ptr->collision_detection;
  collision_tool_type = report_data_ptr->collision_tool_type;
  memcpy(collision_model_params, report_data_ptr->collision_model_params, sizeof(float) * 6);
  memcpy(voltages, report_data_ptr->voltages, sizeof(float) * 7);
  memcpy(currents, report_data_ptr->currents, sizeof(float) * 7);
  
  cgpio_state = report_data_ptr->cgpio_state;
  cgpio_code = report_data_ptr->cgpio_code;
  memcpy(cgpio_input_digitals, report_data_ptr->cgpio_input_digitals, sizeof(int) * 2);
  memcpy(cgpio_output_digitals, report_data_ptr->cgpio_output_digitals, sizeof(int) * 2);
  memcpy(cgpio_input_analogs, report_data_ptr->cgpio_input_analogs, sizeof(float) * 2);
  memcpy(cgpio_output_analogs, report_data_ptr->cgpio_output_analogs, sizeof(float) * 2);
  memcpy(cgpio_input_conf, report_data_ptr->cgpio_input_conf, 16);
  memcpy(cgpio_output_conf, report_data_ptr->cgpio_output_conf, 16);

  memcpy(ft_ext_force, report_data_ptr->ft_ext_force, sizeof(float) * 6);
  memcpy(ft_raw_force, report_data_ptr->ft_raw_force, sizeof(float) * 6);
  iden_progress = report_data_ptr->iden_progress;

  memcpy(pose_aa, report_data_ptr->pose_aa, sizeof(float) * 6);

  configuration_switch = report_data_ptr->configuration_switch;
  is_reduced_mode = report_data_ptr->is_reduced_mode;
  memcpy(reduced_tcp_boundary, report_data_ptr->reduced_tcp_boundary, sizeof(reduced_tcp_boundary));
  reduced_max_tcp_speed = report_data_ptr->reduced_max_tcp_speed;
  reduced_max_joint_spped = report_data_ptr->reduced_max_joint_spped;
  memcpy(reduced_joint_limits, report_data_ptr->reduced_joint_limits, sizeof(reduced_joint_limits));
  is_fence_mode = report_data_ptr->is_fence_mode;
  is_collision_rebound = report_data_ptr->is_collision_rebound;
  cgpio_alarm_code = report_data_ptr->cgpio_alarm_code;
  status_switch = report_data_ptr->status_switch;
  monitor_device_type = report_data_ptr->monitor_device_type;
  monitor_device_state = report_data_ptr->monitor_device_state;
  monitor_device_pos = report_data_ptr->monitor_device_pos;
  monitor_device_speed = report_data_ptr->monitor_device_speed;
  monitor_device_current = report_data_ptr->monitor_device_current;
  debug_size = report_data_ptr->debug_size;
  debug_data = report_data_ptr->debug_data;
  return ret;
}

int XArmReportData::flush_data(XArmReportData *report_data_ptr)
{
  if (report_data_ptr->report_type == "dev") {
    return _flush_dev_data(report_data_ptr);
  }
  else if (report_data_ptr->report_type == "rich") {
    return _flush_rich_data(report_data_ptr);
  }
  else {
    return _flush_normal_data(report_data_ptr);
  }
}
