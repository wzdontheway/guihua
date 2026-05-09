#include <chrono>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include "src/include/JAKAZuRobot.h"

#ifndef GETDATA_OUTPUT_DIR
#define GETDATA_OUTPUT_DIR "."
#endif

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handle_sigint(int) {
	g_stop = 1;
}

std::string now_string() {
	const auto now = std::chrono::system_clock::now();
	const std::time_t tt = std::chrono::system_clock::to_time_t(now);
	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
		now.time_since_epoch()) % 1000;

	std::tm tm_buf{};
	localtime_r(&tt, &tm_buf);

	std::ostringstream oss;
	oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
		<< "." << std::setw(3) << std::setfill('0') << ms.count();
	return oss.str();
}

long long now_epoch_ms() {
	const auto now = std::chrono::system_clock::now();
	return std::chrono::duration_cast<std::chrono::milliseconds>(
			   now.time_since_epoch())
		.count();
}

void write_header(std::ofstream& out) {
	out << "# timestamp,epoch_ms,left_j1,left_j2,left_j3,left_j4,left_j5,left_j6,left_j7,"
		   "right_j1,right_j2,right_j3,right_j4,right_j5,right_j6,right_j7,"
		   "left_ft_fx,left_ft_fy,left_ft_fz,left_ft_tx,left_ft_ty,left_ft_tz,"
		   "right_ft_fx,right_ft_fy,right_ft_fz,right_ft_tx,right_ft_ty,right_ft_tz,"
		   "left_jt1,left_jt2,left_jt3,left_jt4,left_jt5,left_jt6,left_jt7,"
		   "right_jt1,right_jt2,right_jt3,right_jt4,right_jt5,right_jt6,right_jt7,"
		   "ext_count,ext0_enabled,ext0_inpos,ext0_on_limit,ext0_pos_cmd,ext0_pos_fdb"
		<< '\n';
}

}  // namespace

int main(int argc, char** argv) {
	std::signal(SIGINT, handle_sigint);

	std::string robot_ip = "10.5.5.100";
	std::string local_ip = "10.5.5.107";
	std::string output_file = std::string(GETDATA_OUTPUT_DIR) + "/joint_ext_log.txt";
	int sample_ms = 100;
	int duration_s = 0;
	int ext_id = 0;

	if (argc > 1) robot_ip = argv[1];
	if (argc > 2) local_ip = argv[2];
	if (argc > 3) output_file = argv[3];
	if (argc > 4) sample_ms = std::max(1, std::atoi(argv[4]));
	if (argc > 5) duration_s = std::max(0, std::atoi(argv[5]));
	if (argc > 6) ext_id = std::atoi(argv[6]);

	std::ofstream out(output_file.c_str(), std::ios::out | std::ios::trunc);
	if (!out.is_open()) {
		std::cerr << "无法打开输出文件: " << output_file << std::endl;
		return -1;
	}
	write_header(out);

	JAKAZuRobot demo;
	std::cout << "连接机器人: " << robot_ip << std::endl;
	if (demo.login_in(robot_ip.c_str()) != 0) {
		std::cerr << "login_in 失败" << std::endl;
		return -2;
	}

	if (demo.edg_init(true, local_ip.c_str()) != 0) {
		std::cerr << "edg_init 失败, local_ip=" << local_ip << std::endl;
		demo.login_out();
		return -3;
	}

	if (demo.set_torque_sensor_mode(1) != 0) {
		std::cerr << "set_torque_sensor_mode(1) 失败, 将继续采集但力矩数据可能无效" << std::endl;
	}

	std::cout << "开始采样, Ctrl+C 结束。" << std::endl;
	std::cout << "输出文件: " << output_file << std::endl;

	const auto start_tp = std::chrono::steady_clock::now();
	int sample_count = 0;

	while (!g_stop) {
		if (duration_s > 0) {
			const auto elapsed_s = std::chrono::duration_cast<std::chrono::seconds>(
				std::chrono::steady_clock::now() - start_tp)
									   .count();
			if (elapsed_s >= duration_s) {
				break;
			}
		}

		demo.edg_recv();

		JointValue left_joint{};
		JointValue right_joint{};
		CartesianPose left_pose{};
		CartesianPose right_pose{};
		CartesianPose left_sensor_torque{};
		CartesianPose right_sensor_torque{};
		JointValue left_joint_torque{};
		JointValue right_joint_torque{};

		const int left_ret = demo.edg_get_stat(0, &left_joint, &left_pose, &left_sensor_torque, &left_joint_torque);
		const int right_ret = demo.edg_get_stat(1, &right_joint, &right_pose, &right_sensor_torque, &right_joint_torque);

		ExtAxisStatusList ext_status{};
		const int ext_ret = demo.get_ext_status(&ext_status, ext_id);

		const std::string ts = now_string();
		const long long epoch_ms = now_epoch_ms();

		out << ts << "," << epoch_ms;

		if (left_ret == 0) {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << "," << left_joint.jVal[i];
			}
		} else {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << ",nan";
			}
		}

		if (right_ret == 0) {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << "," << right_joint.jVal[i];
			}
		} else {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << ",nan";
			}
		}

		if (left_ret == 0) {
			out << "," << left_sensor_torque.tran.x
				<< "," << left_sensor_torque.tran.y
				<< "," << left_sensor_torque.tran.z
				<< "," << left_sensor_torque.rpy.rx
				<< "," << left_sensor_torque.rpy.ry
				<< "," << left_sensor_torque.rpy.rz;
		} else {
			out << ",nan,nan,nan,nan,nan,nan";
		}

		if (right_ret == 0) {
			out << "," << right_sensor_torque.tran.x
				<< "," << right_sensor_torque.tran.y
				<< "," << right_sensor_torque.tran.z
				<< "," << right_sensor_torque.rpy.rx
				<< "," << right_sensor_torque.rpy.ry
				<< "," << right_sensor_torque.rpy.rz;
		} else {
			out << ",nan,nan,nan,nan,nan,nan";
		}

		if (left_ret == 0) {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << "," << left_joint_torque.jVal[i];
			}
		} else {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << ",nan";
			}
		}

		if (right_ret == 0) {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << "," << right_joint_torque.jVal[i];
			}
		} else {
			for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
				out << ",nan";
			}
		}

		if (ext_ret == 0 && ext_status.count > 0) {
			const ExtAxisStatus& s = ext_status.status[0];
			out << "," << ext_status.count
				<< "," << s.is_enabled
				<< "," << s.is_inpos
				<< "," << s.is_on_limit
				<< "," << s.pos_cmd
				<< "," << s.pos_fdb;
		} else {
			out << ",0,nan,nan,nan,nan,nan";
		}

		out << '\n';
		++sample_count;
		// Batch flushes reduce disk I/O contention when RGBD recording is active.
		if (sample_count % 20 == 0) {
			out.flush();
		}

		if (sample_count % 10 == 0) {
			std::cout << "已采样 " << sample_count << " 条" << "\r" << std::flush;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(sample_ms));
	}

	std::cout << std::endl;
	std::cout << "采样结束, 共 " << sample_count << " 条" << std::endl;

	demo.login_out();
	out.flush();
	out.close();
	std::cout << "日志已写入: " << output_file << std::endl;
	return 0;
}
