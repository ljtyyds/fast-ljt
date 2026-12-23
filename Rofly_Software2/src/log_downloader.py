#!/usr/bin/env python3
import sys
import time
import os
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, QListWidget, 
                           QPushButton, QLabel, QProgressBar, QComboBox, QHBoxLayout, 
                           QTextEdit, QScrollArea, QFileDialog, QMessageBox, QDialog,QCheckBox, QListWidgetItem)
from PyQt5.QtCore import QTimer, Qt
from pymavlink import mavutil
import glob
import json
'''
    This is a Python launguage implementation od a drone flight control log downloader.
    using following packages:
        --PyQt5:as an implementation of UI interface
        --pymavlink:bridge between program and flight control
        --glob:automatic scanning serial port device
        --json:save && read the saved data of IP/name/password/file path
        --paramiko:scp connection
        --shutil:delete temporary files
    I know it looks bloated and piled up but that's just how python is.
'''
class LogDownloader(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('MAVLink日志下载器')
        self.setGeometry(100, 100, 1000, 800) 
        # 加载SCP历史记录用来实现保留前几次输入作为默认
        self.scp_history = self.load_scp_history()
        # 主窗口部件
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)   
        # 串口和波特率选择布局
        port_layout = QHBoxLayout()
        port_group = QVBoxLayout()
        port_label = QLabel('串口:')
        port_label.setStyleSheet("font-weight: bold;")
        self.port_combo = QComboBox()
        port_group.addWidget(port_label)
        port_group.addWidget(self.port_combo)
        port_layout.addLayout(port_group)

        baud_group = QVBoxLayout()
        baud_label = QLabel('波特率:')
        baud_label.setStyleSheet("font-weight: bold;")
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(['921600', '115200', '57600'])
        self.baud_combo.setCurrentText('921600')  # 默认波特率
        baud_group.addWidget(baud_label)
        baud_group.addWidget(self.baud_combo)
        port_layout.addLayout(baud_group)
        
        # 保存目录选择
        save_group = QVBoxLayout()
        save_label = QLabel('保存目录:')
        save_label.setStyleSheet("font-weight: bold;")
        save_layout = QHBoxLayout()
        self.save_path_label = QLabel(os.getcwd())
        self.save_path_label.setStyleSheet("background-color: white; padding: 5px;")
        save_layout.addWidget(self.save_path_label)
        self.choose_dir_button = QPushButton('选择目录')
        self.choose_dir_button.clicked.connect(self.choose_save_directory)
        save_layout.addWidget(self.choose_dir_button)
        save_group.addWidget(save_label)
        save_group.addLayout(save_layout)
        port_layout.addLayout(save_group)
        
        layout.addLayout(port_layout)
        
        # 连接飞控按钮
        button_layout = QHBoxLayout()
        self.connect_button = QPushButton('连接到飞控')
        self.connect_button.setStyleSheet("background-color: #4CAF50; color: white; padding: 10px;")
        self.connect_button.clicked.connect(self.connect_vehicle)
        button_layout.addWidget(self.connect_button)
        
        # 断开连接按钮
        self.disconnect_button = QPushButton('断开连接')
        self.disconnect_button.setStyleSheet("background-color: #f44336; color: white; padding: 10px;")
        self.disconnect_button.clicked.connect(self.disconnect_vehicle)
        self.disconnect_button.setEnabled(False)
        button_layout.addWidget(self.disconnect_button)
        
        layout.addLayout(button_layout)
        
        # 状态标签
        self.status_label = QLabel('未连接')
        self.status_label.setStyleSheet("font-weight: bold; color: #666;")
        layout.addWidget(self.status_label)
        
        # 详细信息标签
        self.detail_label = QLabel('')
        layout.addWidget(self.detail_label)
        
        # 调试信息文本框（精简）
        debug_label = QLabel('调试信息:')
        debug_label.setStyleSheet("font-weight: bold;")
        layout.addWidget(debug_label)
        self.debug_text = QTextEdit()
        self.debug_text.setReadOnly(True)
        self.debug_text.setMaximumHeight(100)
        self.debug_text.setStyleSheet("background-color: #f8f8f8;")
        layout.addWidget(self.debug_text)
        
        # 日志列表区域
        log_label = QLabel('可用日志文件:')
        log_label.setStyleSheet("font-weight: bold;")
        layout.addWidget(log_label)
        
        # 全选日志的复选框
        select_all_layout = QHBoxLayout()
        self.select_all_checkbox = QCheckBox('全选')
        self.select_all_checkbox.stateChanged.connect(self.toggle_select_all)
        select_all_layout.addWidget(self.select_all_checkbox)
        select_all_layout.addStretch()
        layout.addLayout(select_all_layout)
        
        # 日志列表
        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        scroll_area.setMinimumHeight(200)
        
        self.log_list = QListWidget()
        self.log_list.setAlternatingRowColors(True)
        scroll_area.setWidget(self.log_list)
        layout.addWidget(scroll_area)
        
        # 创建进度条
        self.progress_bar = QProgressBar()
        self.progress_bar.setStyleSheet("""
            QProgressBar {
                border: 2px solid grey;
                border-radius: 5px;
                text-align: center;
            }
            QProgressBar::chunk {
                background-color: #4CAF50;
            }
        """)
        layout.addWidget(self.progress_bar)
        
        # 创建按钮
        action_layout = QHBoxLayout()
        self.refresh_button = QPushButton('刷新日志列表')
        # 颜色
        self.refresh_button.setStyleSheet("""
            QPushButton {
                padding: 10px;
                background-color: #2196F3;
                color: white;
                border: none;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #1976D2;
            }
        """)
        self.refresh_button.clicked.connect(self.refresh_logs)
        action_layout.addWidget(self.refresh_button)
        
        self.clear_logs_button = QPushButton('清空飞控日志')
        self.clear_logs_button.setStyleSheet("""
            QPushButton {
                padding: 10px;
                background-color: #f44336;
                color: white;
                border: none;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #d32f2f;
            }
        """)
        self.clear_logs_button.clicked.connect(self.clear_logs)
        action_layout.addWidget(self.clear_logs_button)
        
        layout.addLayout(action_layout)
        
        # 下载按钮布局
        download_layout = QHBoxLayout()
        self.download_button = QPushButton('下载到本地')
        self.download_button.setStyleSheet("""
            QPushButton {
                padding: 10px;
                background-color: #4CAF50;
                color: white;
                border: none;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #388E3C;
            }
        """)
        self.download_button.clicked.connect(self.download_selected_log)
        download_layout.addWidget(self.download_button)
        
        self.scp_download_button = QPushButton('下载到指定IP')
        self.scp_download_button.setStyleSheet("""
            QPushButton {
                padding: 10px;
                background-color: #4CAF50;
                color: white;
                border: none;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #388E3C;
            }
        """)
        self.scp_download_button.clicked.connect(self.scp_download)
        download_layout.addWidget(self.scp_download_button)
        
        layout.addLayout(download_layout)
        
        # MAVLink连接
        self.mav_connection = None
        self.log_sizes = {}
        
        # 创建定时器用于刷新串口列表
        self.port_timer = QTimer()
        self.port_timer.timeout.connect(self.refresh_ports)
        self.port_timer.start(2000)  # 每2秒刷新一次
        
        # 初始化刷新串口列表
        self.refresh_ports()
        
    def choose_save_directory(self):
        """选择保存目录"""
        dir_path = QFileDialog.getExistingDirectory(self, "选择保存目录", os.getcwd())
        if dir_path:
            # 确保路径是绝对路径
            dir_path = os.path.abspath(dir_path)
            self.save_path_label.setText(dir_path)
            
    def add_debug_message(self, message):
        """添加调试信息到文本框"""
        try:
            timestamp = time.strftime("%H:%M:%S", time.localtime())
            new_message = f"[{timestamp}] {message}"
            self.debug_text.append(new_message)
            # 使用 QTimer 来延迟滚动到底部
            QTimer.singleShot(0, lambda: self.debug_text.verticalScrollBar().setValue(
                self.debug_text.verticalScrollBar().maximum()
            ))
        except Exception as e:
            print(f"添加调试信息失败: {str(e)}")
        
    def update_status(self, message, is_error=False):
        """更新状态标签"""
        try:
            self.status_label.setText(message)
            if is_error:
                self.status_label.setStyleSheet("font-weight: bold; color: #f44336;")
            else:
                self.status_label.setStyleSheet("font-weight: bold; color: #4CAF50;")
        except Exception as e:
            print(f"更新状态失败: {str(e)}")
        
    def refresh_ports(self):
        """刷新可用串口列表"""
        ports = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
        current_text = self.port_combo.currentText()
        self.port_combo.clear()
        for port in ports:
            self.port_combo.addItem(port)
            
        # 如果是首次加载且存在/dev/ttyACM0，则选择它
        if not current_text and '/dev/ttyACM0' in ports:
            index = self.port_combo.findText('/dev/ttyACM0')
            self.port_combo.setCurrentIndex(index)
        # 否则保持当前选择
        else:
            index = self.port_combo.findText(current_text)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)
            
        self.connect_button.setEnabled(len(ports) > 0)
        if len(ports) == 0:
            self.update_status("未检测到串口设备", True)
            
    def disconnect_vehicle(self):
        """断开连接"""
        if self.mav_connection:
            try:
                self.mav_connection.close()
            except:
                pass
            finally:
                self.mav_connection = None
                self.update_status('已断开连接')
                self.detail_label.setText('')
                self.connect_button.setEnabled(True)
                self.disconnect_button.setEnabled(False)
                self.log_list.clear()
                self.progress_bar.setValue(0)
                
    def connect_vehicle(self):
        """连接"""
        try:
            if self.mav_connection:
                self.disconnect_vehicle()
                
            selected_port = self.port_combo.currentText()
            if not selected_port:
                self.update_status('错误：没有可用的串口', True)
                return
                
            selected_baud = int(self.baud_combo.currentText())
            self.update_status(f'正在连接到 {selected_port} (波特率: {selected_baud})...')
            self.add_debug_message(f'尝试连接 {selected_port} @ {selected_baud}')
            
            self.mav_connection = mavutil.mavlink_connection(
                selected_port,
                baud=selected_baud,
                dialect='ardupilotmega',
                source_system=255,
                source_component=0,
                autoreconnect=True,
                force_connected=True
            )
            
            self.add_debug_message('MAVLink连接已创建，等待连接稳定...')
            # 初始化延时
            time.sleep(2)
            
            # 设置超时等待任何消息
            start_time = time.time()
            message_received = False
            attitude_received = False
            last_bad_data_time = 0
            
            while True:
                if time.time() - start_time > 15:
                    raise Exception("等待消息超时")
                    
                msg = self.mav_connection.recv_match(blocking=False)
                if msg:
                    msg_type = msg.get_type()
                    
                    # 对于BAD_DATA，限制日志显示频率
                    if msg_type == 'BAD_DATA':
                        current_time = time.time()
                        if current_time - last_bad_data_time >= 1:
                            self.add_debug_message('收到错误数据，可能正在等待连接稳定...')
                            last_bad_data_time = current_time
                        continue
                        
                    self.add_debug_message(f'收到消息: {msg_type}')
                    message_received = True
                    
                    if msg_type == 'HEARTBEAT':
                        self.add_debug_message(f'收到心跳包！系统类型: {msg.type}')
                        break
                    elif msg_type == 'ATTITUDE':
                        attitude_received = True
                    if attitude_received and message_received:
                        self.add_debug_message('已收到足够的消息，认为连接成功')
                        break
                        
                if (time.time() - start_time) % 2 < 0.1:
                    try:
                        self.mav_connection.mav.heartbeat_send(
                            mavutil.mavlink.MAV_TYPE_GCS,
                            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                            0, 0, 0
                        )
                        self.add_debug_message('发送心跳包...')
                    except:
                        pass
                    
                time.sleep(0.1)
                QApplication.processEvents()
                self.update_status(f'等待消息...已等待 {int(time.time() - start_time)} 秒')
                
            if message_received:
                self.update_status('已连接到飞控')
                self.detail_label.setText('连接成功！正在初始化...')
                self.connect_button.setEnabled(False)
                self.disconnect_button.setEnabled(True)
                
                if not self.mav_connection.target_system:
                    self.mav_connection.target_system = 1
                if not self.mav_connection.target_component:
                    self.mav_connection.target_component = 1
                
                self.detail_label.setText(f'系统ID: {self.mav_connection.target_system}, 组件ID: {self.mav_connection.target_component}')
                
                time.sleep(1)
                self.refresh_logs()
            
        except Exception as e:
            error_msg = str(e)
            self.update_status(f'连接失败: {error_msg}', True)
            self.add_debug_message(f'错误: {error_msg}')
            self.detail_label.setText('请尝试：\n1. 检查串口权限\n2. 断开重连飞控\n3. 尝试其他波特率')
            if self.mav_connection:
                self.mav_connection.close()
                self.mav_connection = None
                
    def toggle_select_all(self, state):
        """切换日志全选状态"""
        for i in range(self.log_list.count()):
            self.log_list.item(i).setCheckState(state)
            
    def refresh_logs(self):
        """刷新日志列表"""
        self.add_debug_message('开始刷新日志列表...')
        if not self.mav_connection:
            self.update_status('错误：未连接到飞控', True)
            self.add_debug_message('错误：未连接到飞控')
            return
            
        self.update_status('正在获取日志列表...')
        self.log_list.clear()
        self.log_sizes = {}
        QApplication.processEvents()
        try:
            # 先清空消息缓冲区
            while self.mav_connection.recv_match(blocking=False):
                pass
            self.add_debug_message('发送日志列表请求...')
            self.mav_connection.mav.log_request_list_send(
                self.mav_connection.target_system,
                self.mav_connection.target_component,
                0,
                0xFFFF
            )
            
            start_time = time.time()
            logs = []
            total_logs = 0
            received_logs = set()  # 用于跟踪已接收的日志ID
            last_log_id = -1  # 用于检查日志ID的连续性
            last_message_time = time.time()  # 记录最后收到消息的时间
            
            while time.time() - start_time < 10:  # 增加总超时时间到10秒
                # 使用非阻塞模式接收消息更快
                msg = self.mav_connection.recv_match(type=['LOG_ENTRY'], blocking=False)
                
                if msg is not None:
                    if msg.get_type() == 'LOG_ENTRY':
                        last_message_time = time.time()  # 更新最后收到消息的时间
                        
                        self.add_debug_message(
                            f'收到日志条目: ID={msg.id}, 大小={msg.size}, '
                            f'时间戳={msg.time_utc}, 总日志数={msg.num_logs}'
                        )
                        
                        # 检查日志ID的连续性
                        if last_log_id != -1 and msg.id != last_log_id + 1:
                            self.add_debug_message(
                                f'警告：日志ID不连续，从 {last_log_id} 跳到 {msg.id}'
                            )
                        
                        last_log_id = msg.id
                        
                        # 检查是否已经接收过这个日志
                        if msg.id in received_logs:
                            self.add_debug_message(f'跳过重复的日志ID: {msg.id}')
                            continue
                            
                        received_logs.add(msg.id)
                        
                        try:
                            if msg.time_utc > 0 and msg.time_utc < time.time():
                                log_datetime = time.localtime(msg.time_utc)
                                time_str = f"| {time.strftime('%Y-%m-%d %H:%M:%S', log_datetime)} "
                            else:
                                time_str = "| 无时间信息 "
                        except Exception as e:
                            time_str = "| 无时间信息 "
                            self.add_debug_message(f'时间戳处理错误: {str(e)}')
                            
                        # 格式化大小显示
                        size_kb = msg.size / 1024
                        if size_kb >= 1024:
                            size_str = f"| {size_kb/1024:.2f} MB"
                        else:
                            size_str = f"| {size_kb:.1f} KB"
                            
                        # 显示文本
                        log_text = f'日志 #{msg.id:03d} {time_str}{size_str}'
                        logs.append(log_text)
                        
                        # 创建带复选框的列表项
                        item = QListWidgetItem(log_text)
                        item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
                        item.setCheckState(Qt.Unchecked)
                        self.log_list.addItem(item)
                        
                        self.log_sizes[msg.id] = msg.size
                        QApplication.processEvents()
                        
                        # 更新总日志数
                        if msg.num_logs > 0:
                            total_logs = msg.num_logs
                            self.add_debug_message(f'更新总日志数: {total_logs}')
                        
                        # 如果已经收到所有日志，提前退出循环
                        if total_logs > 0 and len(received_logs) >= total_logs:
                            self.add_debug_message(f'已收到所有 {total_logs} 个日志文件')
                            break
                
                # 检查是否长时间没有收到消息
                if time.time() - last_message_time > 2:  # 如果2秒没有收到消息
                    self.add_debug_message('重新发送日志列表请求...')
                    self.mav_connection.mav.log_request_list_send(
                        self.mav_connection.target_system,
                        self.mav_connection.target_component,
                        0,
                        0xFFFF
                    )
                    last_message_time = time.time()
                
                time.sleep(0.01)  # 短暂休眠
                QApplication.processEvents()
            
            if not logs:
                self.update_status('未找到日志文件', True)
                self.add_debug_message('未收到任何LOG_ENTRY消息')
            else:
                self.update_status(f'找到 {len(logs)} 个日志文件')
                self.add_debug_message(f'成功显示 {len(logs)} 个日志文件')
                self.add_debug_message(f'日志ID列表: {sorted(received_logs)}')
                
                # 检查是否有缺失的日志ID
                if received_logs:
                    min_id = min(received_logs)
                    max_id = max(received_logs)
                    missing_ids = set(range(min_id, max_id + 1)) - received_logs
                    if missing_ids:
                        self.add_debug_message(f'警告：以下日志ID缺失: {sorted(missing_ids)}')
                
        except Exception as e:
            self.update_status(f'获取日志列表失败: {str(e)}', True)
            self.add_debug_message(f'错误: {str(e)}')
            # 如果连接出现问题，尝试重新连接
            if not self.mav_connection or not self.mav_connection.recv_match(blocking=False):
                self.disconnect_vehicle()
                self.connect_vehicle()
            
    def download_selected_log(self, save_dir):
        """下载选中的日志"""
        if not self.mav_connection:
            self.update_status('错误：未连接到飞控', True)
            return
            
        # 获取选中的日志ID列表
        selected_logs = self.get_selected_logs()
        if not selected_logs:
            self.update_status('请先选择要下载的日志文件', True)
            return
            
        # 下载每个选中的日志
        success_logs = []
        failed_logs = []
        
        # 获取保存目录
        if not isinstance(save_dir, str):
            save_dir = self.save_path_label.text()
            if not save_dir:
                self.update_status('错误：未设置保存目录', True)
                return
                
        # 确保保存目录存在
        try:
            os.makedirs(save_dir, exist_ok=True)
        except Exception as e:
            self.update_status(f'错误：无法创建保存目录: {str(e)}', True)
            return
        
        for log_id in selected_logs:
            # 获取日志大小
            if log_id not in self.log_sizes:
                failed_logs.append(f'日志 #{log_id} (未知大小)')
                continue
                
            # 确认是否覆盖已存在的文件
            save_path = os.path.join(save_dir, f'log_{log_id}.bin')
            if os.path.exists(save_path):
                reply = QMessageBox.question(
                    self,
                    '文件已存在',
                    f'文件 {save_path} 已存在，是否覆盖？',
                    QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.No
                )
                if reply == QMessageBox.No:
                    continue
                    
            log_size = self.log_sizes[log_id]
            self.update_status(f'正在下载日志 #{log_id}...')
            self.progress_bar.setValue(0)
            QApplication.processEvents()
            
            # 记录开始时间
            start_download_time = time.time()
            
            try:
                # 创建临时缓冲区来存储数据包
                data_buffer = {}
                next_offset = 0
                written_bytes = 0  # 实际写入文件的字节数
                retries = 0
                max_retries = 3
                chunk_size = 2000000  # 增加到2MB
                last_request_time = {}  # 记录每个块的最后请求时间
                received_chunks = set()  # 用于跟踪已接收的数据块
                pending_requests = set()  # 跟踪正在等待的请求
                max_parallel_requests = 8  # 增加到8个并行请求
                request_timeout = 0.2  # 0.2秒超时
                
                def request_chunk(offset):
                    """请求指定偏移量的数据块"""
                    if offset >= log_size or offset in pending_requests:
                        return False
                    
                    size = min(chunk_size, log_size - offset)
                    self.mav_connection.mav.log_request_data_send(
                        self.mav_connection.target_system,
                        self.mav_connection.target_component,
                        log_id,
                        offset,
                        size
                    )
                    pending_requests.add(offset)
                    last_request_time[offset] = time.time()
                    return True
                
                # 初始发送多个并行请求
                for i in range(max_parallel_requests):
                    request_chunk(i * chunk_size)
                
                with open(save_path, 'wb') as log_file:
                    last_progress_update = time.time()
                    
                    while written_bytes < log_size:
                        # 使用非阻塞模式接收消息
                        msg = self.mav_connection.recv_match(type='LOG_DATA', blocking=False)
                        current_time = time.time()
                        
                        # 检查超时的请求并重试
                        for offset in list(pending_requests):
                            if current_time - last_request_time[offset] > request_timeout:
                                pending_requests.remove(offset)
                                if offset not in received_chunks and retries < max_retries:
                                    request_chunk(offset)
                                    retries += 1
                        
                        # 发送新的请求以保持并行数量
                        while len(pending_requests) < max_parallel_requests:
                            next_request_offset = next_offset + (len(pending_requests) * chunk_size)
                            if not request_chunk(next_request_offset):
                                break
                        
                        if msg is None:
                            time.sleep(0.001)
                            continue
                        
                        if msg.id != log_id:
                            continue
                            
                        try:
                            # 处理数据包
                            if msg.data is None or msg.count == 0:
                                continue
                                
                            data = bytes(msg.data[:msg.count])
                            if not data:
                                continue
                                
                            if msg.ofs < 0 or msg.ofs >= log_size:
                                continue
                                
                            # 移除已完成的请求
                            if msg.ofs in pending_requests:
                                pending_requests.remove(msg.ofs)
                            
                            # 检查是否已经接收过这个数据块
                            if msg.ofs in received_chunks:
                                continue
                                
                            received_chunks.add(msg.ofs)
                            data_buffer[msg.ofs] = data
                            
                            # 检查是否可以写入连续的数据
                            while next_offset in data_buffer:
                                chunk = data_buffer[next_offset]
                                log_file.write(chunk)
                                written_bytes += len(chunk)
                                del data_buffer[next_offset]
                                next_offset += len(chunk)
                            
                            # 更新进度
                            if current_time - last_progress_update > 0.1:
                                progress = int((written_bytes / log_size) * 100)
                                self.progress_bar.setValue(progress)
                                self.update_status(f'下载中: {progress}%')
                                last_progress_update = current_time
                                QApplication.processEvents()
                            
                        except Exception as e:
                            self.add_debug_message(f'处理数据包时出错: {str(e)}')
                            continue
                    
                    # 验证数据完整性
                    if written_bytes == log_size:
                        total_time = time.time() - start_download_time
                        avg_speed = (written_bytes / 1024) / total_time
                        self.update_status(
                            f'日志 #{log_id} 下载完成 (用时: {total_time:.1f}秒)'
                        )
                        self.progress_bar.setValue(100)
                        success_logs.append(f'日志 #{log_id} ({written_bytes/1024:.1f} KB)')
                    else:
                        raise Exception(f"下载不完整: {written_bytes}/{log_size} 字节")
                
            except Exception as e:
                self.update_status(f'下载失败: {str(e)}', True)
                self.add_debug_message(f'错误: {str(e)}')
                self.progress_bar.setValue(0)
                failed_logs.append(f'日志 #{log_id} ({str(e)})')
                
                # 如果下载失败，删除不完整的文件
                try:
                    if os.path.exists(save_path):
                        os.remove(save_path)
                except:
                    pass
        
        # 所有文件下载完成后显示总结信息
        message = f'下载完成！\n\n保存目录：{save_dir}\n\n'
        
        if success_logs:
            message += f'成功下载：\n' + '\n'.join(success_logs) + '\n\n'
        
        if failed_logs:
            message += f'下载失败：\n' + '\n'.join(failed_logs)
            
        QMessageBox.information(self, '下载完成', message)

    def delete_selected_logs(self):
        """删除日志"""
        if not self.mav_connection:
            self.update_status('错误：未连接到飞控', True)
            return
            
        # # 获取选中的日志ID列表
        # selected_logs = self.get_selected_logs()
        # if not selected_logs:
        #     self.update_status('请先选择要删除的日志文件', True)
        #     return
            
        # 确认删除
        reply = QMessageBox.question(
            self,
            '确认删除',
            # f'确定要删除选中的 {len(selected_logs)} 个日志文件吗？此操作不可恢复！',
            f'确定要删除日志文件吗？此操作不可恢复！',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            try:
                success_logs = []
                failed_logs = []
                
                # for log_id in selected_logs:
                self.mav_connection.mav.log_erase_send(
                    self.mav_connection.target_system,
                    self.mav_connection.target_component,
                    0xFFFF
                )
                # success_logs.append(f'日志 #{log_id}')
                    
                # 等待删除完成
                time.sleep(2)
                self.refresh_logs()
                
                # 显示删除结果
                message = f'删除完成！\n\n'
                if success_logs:
                    message += f'成功删除：\n' + '\n'.join(success_logs) + '\n\n'
                if failed_logs:
                    message += f'删除失败：\n' + '\n'.join(failed_logs)
                    
                QMessageBox.information(self, '完成', message)
                self.update_status('日志已删除')
                
            except Exception as e:
                self.update_status(f'删除日志失败: {str(e)}', True)
                QMessageBox.critical(self, '错误', f'删除日志时发生错误:\n{str(e)}')
                
    def load_scp_history(self):
        """加载SCP下载历史记录"""
        config_path = os.path.join(os.path.expanduser('~'), '.log_downloader_scp_history.json')
        try:
            if os.path.exists(config_path):
                with open(config_path, 'r') as f:
                    return json.load(f)
        except:
            pass
        return []
        
    def save_scp_history(self, ip, username, password, remote_path):
        """保存SCP下载历史记录"""
        # 创建新的历史记录项
        new_entry = {
            'ip': ip,
            'username': username,
            'password': password,
            'remote_path': remote_path
        }
        
        # 移除重复项
        self.scp_history = [entry for entry in self.scp_history 
                          if not (entry['ip'] == ip and 
                                entry['username'] == username and 
                                entry['remote_path'] == remote_path)]
        
        # 添加新项到开头
        self.scp_history.insert(0, new_entry)
        
        # 只保留最近5条记录
        self.scp_history = self.scp_history[:5]
        
        # 保存到文件
        config_path = os.path.join(os.path.expanduser('~'), '.log_downloader_scp_history.json')
        try:
            with open(config_path, 'w') as f:
                json.dump(self.scp_history, f)
        except:
            pass
            
    def scp_download(self):
        """通过SCP下载到指定IP"""
        self.add_debug_message('开始SCP下载流程...')
        if not self.mav_connection:
            self.update_status('错误：未连接到飞控', True)
            self.add_debug_message('错误：未连接到飞控')
            return
            
        # 创建SCP配置对话框
        dialog = QDialog(self)
        dialog.setWindowTitle('SCP下载配置')
        dialog.setModal(True)
        layout = QVBoxLayout(dialog)
        
        # IP地址输入
        ip_layout = QHBoxLayout()
        ip_label = QLabel('IP地址:')
        ip_combo = QComboBox()
        ip_combo.setEditable(True)
        ip_combo.setInsertPolicy(QComboBox.InsertAtTop)
        ip_combo.addItems([entry['ip'] for entry in self.scp_history])
        if self.scp_history:
            ip_combo.setCurrentText(self.scp_history[0]['ip'])
        ip_layout.addWidget(ip_label)
        ip_layout.addWidget(ip_combo)
        layout.addLayout(ip_layout)
        
        # 用户名输入
        user_layout = QHBoxLayout()
        user_label = QLabel('用户名:')
        user_combo = QComboBox()
        user_combo.setEditable(True)
        user_combo.setInsertPolicy(QComboBox.InsertAtTop)
        user_combo.addItems([entry['username'] for entry in self.scp_history])
        if self.scp_history:
            user_combo.setCurrentText(self.scp_history[0]['username'])
        user_layout.addWidget(user_label)
        user_layout.addWidget(user_combo)
        layout.addLayout(user_layout)
        
        # 密码输入
        pass_layout = QHBoxLayout()
        pass_label = QLabel('密码:')
        pass_combo = QComboBox()
        pass_combo.setEditable(True)
        pass_combo.setInsertPolicy(QComboBox.InsertAtTop)
        pass_combo.addItems([entry['password'] for entry in self.scp_history])
        if self.scp_history:
            pass_combo.setCurrentText(self.scp_history[0]['password'])
        pass_layout.addWidget(pass_label)
        pass_layout.addWidget(pass_combo)
        layout.addLayout(pass_layout)
        
        # 目标路径输入
        path_layout = QHBoxLayout()
        path_label = QLabel('目标路径:')
        path_combo = QComboBox()
        path_combo.setEditable(True)
        path_combo.setInsertPolicy(QComboBox.InsertAtTop)
        path_combo.addItems([entry['remote_path'] for entry in self.scp_history])
        if self.scp_history:
            path_combo.setCurrentText(self.scp_history[0]['remote_path'])
        path_layout.addWidget(path_label)
        path_layout.addWidget(path_combo)
        layout.addLayout(path_layout)
        
        # 当IP地址改变时，自动填充对应的用户名、密码和路径
        def on_ip_changed(index):
            if 0 <= index < len(self.scp_history):
                entry = self.scp_history[index]
                user_combo.setCurrentText(entry['username'])
                pass_combo.setCurrentText(entry['password'])
                path_combo.setCurrentText(entry['remote_path'])
                
        ip_combo.currentIndexChanged.connect(on_ip_changed)
        
        # 按钮
        button_box = QHBoxLayout()
        ok_button = QPushButton('确定')
        cancel_button = QPushButton('取消')
        button_box.addWidget(ok_button)
        button_box.addWidget(cancel_button)
        layout.addLayout(button_box)
        
        # 连接信号
        ok_button.clicked.connect(dialog.accept)
        cancel_button.clicked.connect(dialog.reject)
        
        if dialog.exec_() == QDialog.Accepted:
            ip = ip_combo.currentText()
            username = user_combo.currentText()
            password = pass_combo.currentText()
            remote_path = path_combo.currentText()
            
            self.add_debug_message(f'SCP配置: IP={ip}, 用户名={username}, 路径={remote_path}')
            
            if not all([ip, username, password, remote_path]):
                self.add_debug_message('错误：请填写所有字段')
                QMessageBox.warning(self, '错误', '请填写所有字段')
                return
                
            # 保存历史记录
            self.save_scp_history(ip, username, password, remote_path)
            
            # 获取选中的日志
            selected_logs = self.get_selected_logs()
            if not selected_logs:
                self.add_debug_message('错误：未选择日志')
                QMessageBox.warning(self, '错误', '请选择要下载的日志')
                return
                
            # 创建临时目录
            import shutil
            temp_dir = os.path.join(self.save_path_label.text(), 'temp_scp')
            os.makedirs(temp_dir, exist_ok=True)
            self.add_debug_message(f'创建临时目录: {temp_dir}')
            
            try:
                # 第一步：下载日志到临时目录
                self.add_debug_message('开始下载日志到临时目录...')
                self.download_selected_log(temp_dir)
                
                # 第二步：使用SCP传输文件
                self.add_debug_message('开始SCP传输...')
                self.progress_bar.setValue(50)
                self.update_status('正在连接远程服务器...')
                
                import paramiko
                import socket
                
                # 检查SSH端口
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(5)
                result = sock.connect_ex((ip, 22))
                sock.close()
                
                if result != 0:
                    raise Exception(f'无法连接到 {ip}:22，请检查：\n1. 服务器是否开启\n2. 防火墙设置\n3. SSH服务是否运行')
                
                # 连接SSH
                ssh = paramiko.SSHClient()
                ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
                ssh.connect(ip, username=username, password=password, timeout=10)
                
                # 打开SFTP
                sftp = ssh.open_sftp()
                
                # 确保远程目录存在
                try:
                    sftp.stat(remote_path)
                except:
                    sftp.mkdir(remote_path)
                
                # 传输文件
                total_files = len(selected_logs)
                for i, log_id in enumerate(selected_logs):
                    local_path = os.path.join(temp_dir, f'log_{log_id}.bin')                   
                    remote_file = os.path.join(remote_path, f'log_{log_id}.bin')                 
                    self.update_status(f'正在传输日志 #{log_id}...')
                    self.progress_bar.setValue(50 + int((i / total_files) * 50))
                    
                    sftp.put(local_path, remote_file)
                    self.add_debug_message(f'文件传输完成: {remote_file}')
                
                sftp.close()
                ssh.close()
                
                self.progress_bar.setValue(100)
                self.update_status('SCP传输完成')
                QMessageBox.information(self, '完成', f'成功传输 {len(selected_logs)} 个日志文件到 {ip}:{remote_path}')
                
            except Exception as e:
                self.update_status(f'SCP传输失败: {str(e)}', True)
                QMessageBox.critical(self, '错误', f'SCP传输失败: {str(e)}')
            finally:
                # 清理临时目录
                try:
                    shutil.rmtree(temp_dir)
                    self.add_debug_message('清理临时目录完成')
                except Exception as e:
                    self.add_debug_message(f'清理临时目录失败: {str(e)}')

    def get_selected_logs(self):
        """获取选中的日志ID列表"""
        selected_logs = []
        for i in range(self.log_list.count()):
            item = self.log_list.item(i)
            if item.checkState() == Qt.Checked:
                log_id = int(item.text().split('#')[1].split(' ')[0])
                selected_logs.append(log_id)
        return selected_logs
        
    def download_single_log(self, log_id, save_dir):
        """下载单个日志文件到指定目录"""
        if log_id not in self.log_sizes:
            raise Exception(f'未知的日志大小: {log_id}')
            
        save_path = os.path.join(save_dir, f'log_{log_id}.bin')
        log_size = self.log_sizes[log_id]
        
        try:
            with open(save_path, 'wb') as log_file:
                offset = 0
                while offset < log_size:
                    self.mav_connection.mav.log_request_data_send(
                        self.mav_connection.target_system,
                        self.mav_connection.target_component,
                        log_id,
                        offset,
                        min(90, log_size - offset)
                    )
                    
                    msg = self.mav_connection.recv_match(type='LOG_DATA', blocking=True, timeout=1)
                    if msg is None:
                        raise Exception('等待数据超时')
                        
                    if msg.id != log_id:
                        continue
                        
                    if msg.data is None or msg.count == 0:
                        continue
                        
                    data = bytes(msg.data[:msg.count])
                    log_file.write(data)
                    offset += len(data)
                    
                    # 更新进度
                    progress = int((offset / log_size) * 100)
                    self.update_status(f'正在下载日志 #{log_id}... ({progress}%)')
                    
        except Exception as e:
            if os.path.exists(save_path):
                os.remove(save_path)
            raise e

    def clear_logs(self):
        """清空飞控上的所有日志"""
        if not self.mav_connection:
            self.update_status('错误：未连接到飞控', True)
            return
            
        reply = QMessageBox.question(
            self,
            '警告：此操作将清空所有日志',
            '注意：此操作将清空飞控上的所有日志文件，且不可恢复！\n\n'
            '当前飞控不支持删除单个日志文件，只能清空所有日志。\n\n'
            '确定要继续吗？',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            try:
                self.update_status('正在清空日志...')
                self.mav_connection.mav.log_erase_send(
                    self.mav_connection.target_system,
                    self.mav_connection.target_component
                )
                # 等待清空完成
                time.sleep(2)
                self.refresh_logs()
                self.update_status('日志已清空')
                QMessageBox.information(self, '完成', '所有日志已成功清空')
            except Exception as e:
                self.update_status(f'清空日志失败: {str(e)}', True)
                QMessageBox.critical(self, '错误', f'清空日志时发生错误:\n{str(e)}')

def main():
    app = QApplication(sys.argv)
    window = LogDownloader()
    window.show()
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()
