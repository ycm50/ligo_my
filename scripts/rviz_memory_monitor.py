#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RViz内存监控和自动重启脚本
当RViz内存占用超过阈值时，保存当前地图并重启RViz
"""

import rospy
import psutil
import subprocess
import time
import os
import signal
import json
from datetime import datetime

def get_ligo_package_path():
    try:
        result = subprocess.check_output(['rospack', 'find', 'ligo'], stderr=subprocess.STDOUT)
        return result.decode().strip()
    except subprocess.CalledProcessError:
        return os.path.expanduser('~/wstest/src/ligo_my')

class RVizMemoryMonitor:
    def __init__(self):
        rospy.init_node('rviz_memory_monitor', anonymous=True)

        ligo_pkg_path = get_ligo_package_path()
        
        # 参数配置
        self.memory_threshold_gb = rospy.get_param('~memory_threshold_gb', 4.0)
        self.memory_threshold_bytes = self.memory_threshold_gb * 1024 * 1024 * 1024
        self.check_interval = rospy.get_param('~check_interval', 5.0)  # 检查间隔（秒）
        self.rviz_config_path = rospy.get_param('~rviz_config', '')
        self.save_map_before_restart = rospy.get_param('~save_map_before_restart', True)
        self.map_save_path = rospy.get_param('~map_save_path', os.path.join(ligo_pkg_path, 'PCD'))
        self.pose_save_path = rospy.get_param('~pose_save_path', os.path.join(ligo_pkg_path, 'Log/last_pose.json'))
        
        self.rviz_process = None
        self.rviz_pid = None
        self.restart_count = 0
        self.last_pose = None
        
        rospy.loginfo(f"RViz内存监控启动，阈值: {self.memory_threshold_gb}GB")
        rospy.loginfo(f"RViz配置文件: {self.rviz_config_path}")
        
    def get_rviz_process(self):
        """查找RViz进程"""
        for proc in psutil.process_iter(['pid', 'name', 'cmdline']):
            try:
                proc_name = proc.info['name'].lower()
                # 排除监控脚本自身和其他非RViz进程
                if proc_name in ['rviz', 'rviz2']:
                    return proc
                # 也检查cmdline
                cmdline = proc.info.get('cmdline', [])
                if cmdline and len(cmdline) > 0:
                    # 检查是否是ros的rviz（通过路径或参数）
                    cmd_str = ' '.join(str(arg) for arg in cmdline).lower()
                    if '/opt/ros' in cmd_str and 'rviz' in cmd_str:
                        return proc
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        return None
    
    def get_process_memory(self, proc):
        """获取进程内存使用（字节）"""
        try:
            return proc.memory_info().rss
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            return 0
    
    def save_current_pose(self):
        """保存当前位姿到文件"""
        try:
            # 尝试从TF或odom话题获取当前位姿
            import tf2_ros
            from geometry_msgs.msg import TransformStamped
            
            tf_buffer = tf2_ros.Buffer()
            listener = tf2_ros.TransformListener(tf_buffer)
            
            # 等待TF可用
            time.sleep(0.5)
            
            try:
                trans = tf_buffer.lookup_transform('camera_init', 'aft_mapped', rospy.Time(0), rospy.Duration(1.0))
                pose_data = {
                    'timestamp': time.time(),
                    'position': {
                        'x': trans.transform.translation.x,
                        'y': trans.transform.translation.y,
                        'z': trans.transform.translation.z
                    },
                    'orientation': {
                        'x': trans.transform.rotation.x,
                        'y': trans.transform.rotation.y,
                        'z': trans.transform.rotation.z,
                        'w': trans.transform.rotation.w
                    }
                }
                
                # 保存到文件
                os.makedirs(os.path.dirname(self.pose_save_path), exist_ok=True)
                with open(self.pose_save_path, 'w') as f:
                    json.dump(pose_data, f, indent=2)
                
                self.last_pose = pose_data
                rospy.loginfo(f"位姿已保存到: {self.pose_save_path}")
                return True
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                rospy.logwarn(f"无法获取TF变换: {e}")
                return False
        except Exception as e:
            rospy.logerr(f"保存位姿失败: {e}")
            return False
    
    def trigger_map_save(self):
        """触发地图保存"""
        try:
            rospy.loginfo("触发地图保存...")
            # 创建保存标记文件，laserMapping节点会检测并保存地图
            save_flag_file = os.path.join(self.map_save_path, '.save_trigger')
            os.makedirs(self.map_save_path, exist_ok=True)
            with open(save_flag_file, 'w') as f:
                f.write(str(time.time()))
            
            # 等待一段时间确保保存完成（地图数据量大时需要更长时间）
            time.sleep(5.0)
            rospy.loginfo("地图保存触发完成")
            return True
        except Exception as e:
            rospy.logerr(f"触发地图保存失败: {e}")
            return False
    
    def restart_rviz(self):
        """重启RViz"""
        rospy.loginfo("准备重启RViz...")
        
        # 1. 保存当前位姿
        self.save_current_pose()
        
        # 2. 触发地图保存
        if self.save_map_before_restart:
            self.trigger_map_save()
        
        # 3. 终止现有RViz进程
        proc = self.get_rviz_process()
        if proc:
            rospy.loginfo(f"终止RViz进程 (PID: {proc.pid})")
            try:
                proc.terminate()
                proc.wait(timeout=5)
            except psutil.TimeoutExpired:
                rospy.logwarn("RViz进程未响应，强制终止")
                proc.kill()
            except Exception as e:
                rospy.logerr(f"终止RViz进程失败: {e}")
        
        # 4. 等待一下确保进程完全退出
        time.sleep(2)
        
        # 5. 启动新的RViz进程
        try:
            cmd = ['rviz']
            if self.rviz_config_path and os.path.exists(self.rviz_config_path):
                cmd.extend(['-d', self.rviz_config_path])
            
            rospy.loginfo(f"启动RViz: {' '.join(cmd)}")
            
            # 使用subprocess启动，不阻塞
            env = os.environ.copy()
            self.rviz_process = subprocess.Popen(
                cmd,
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True
            )
            
            self.restart_count += 1
            rospy.loginfo(f"RViz已重启 (第 {self.restart_count} 次)")
            
            # 等待RViz启动
            time.sleep(3)
            return True
            
        except Exception as e:
            rospy.logerr(f"启动RViz失败: {e}")
            return False
    
    def run(self):
        """主循环"""
        rospy.loginfo("RViz内存监控开始运行...")
        
        # 等待RViz启动
        rospy.loginfo("等待RViz启动...")
        wait_time = 0
        while not rospy.is_shutdown() and wait_time < 30:
            proc = self.get_rviz_process()
            if proc:
                rospy.loginfo(f"检测到RViz进程 (PID: {proc.pid})")
                break
            time.sleep(1)
            wait_time += 1
        
        if not self.get_rviz_process():
            rospy.logwarn("未检测到RViz进程，尝试启动...")
            self.restart_rviz()
        
        # 监控循环
        while not rospy.is_shutdown():
            try:
                proc = self.get_rviz_process()
                if not proc:
                    rospy.logwarn("未检测到RViz进程，尝试启动...")
                    self.restart_rviz()
                    time.sleep(self.check_interval)
                    continue
                
                memory_bytes = self.get_process_memory(proc)
                memory_gb = memory_bytes / (1024 * 1024 * 1024)
                
                rospy.loginfo_throttle(30, f"RViz内存使用: {memory_gb:.2f} GB")
                
                if memory_bytes > self.memory_threshold_bytes:
                    rospy.logwarn(f"RViz内存使用超过阈值: {memory_gb:.2f} GB > {self.memory_threshold_gb} GB")
                    self.restart_rviz()
                
                time.sleep(self.check_interval)
                
            except Exception as e:
                rospy.logerr(f"监控循环出错: {e}")
                time.sleep(self.check_interval)

if __name__ == '__main__':
    try:
        monitor = RVizMemoryMonitor()
        monitor.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"监控脚本异常: {e}")
