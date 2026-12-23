# #!/usr/bin/env python3
# import tkinter as tk
# from tkinter import filedialog, messagebox
# import subprocess
# import os
# import sys

# class PCDViewerGUI:
#     def __init__(self, root):
#         self.root = root
#         self.root.title("PointCloud Viewer-rofly")
#         self.root.geometry("450x250")
#         self.root.resizable(False, False)
        
#         # 尝试设置图标
#         self.set_icon()
        
#         self.setup_ui()
        
#         # 检查pcl_viewer是否可用
#         self.check_pcl_viewer()
    
#     def set_icon(self):
#         """尝试设置应用程序图标"""
#         try:
#             # 尝试从常见路径加载图标
#             icon_paths = [
#                 '/usr/share/icons/hicolor/48x48/apps/',
#                 '/usr/share/pixmaps/',
#                 os.path.join(os.path.dirname(__file__), 'icon.png'),
#                 os.path.join(os.path.dirname(__file__), 'icon.xbm')
#             ]
            
#             for path in icon_paths:
#                 if os.path.exists(path):
#                     if path.endswith('.xbm'):
#                         self.root.iconbitmap(path)
#                     else:
#                         photo = tk.PhotoImage(file=path)
#                         self.root.iconphoto(False, photo)
#                     break
#         except:
#             pass  # 图标设置失败不影响主要功能
    
#     def setup_ui(self):
#         """设置用户界面"""
#         # 主框架
#         main_frame = tk.Frame(self.root, padx=25, pady=25)
#         main_frame.pack(fill=tk.BOTH, expand=True)
        
#         # 标题
#         title_label = tk.Label(main_frame, text="PointCloud Viewer", 
#                               font=("Arial", 18, "bold"))
#         title_label.pack(pady=(0, 25))
        
#         # 运行bash命令的按钮
#         bash_button = tk.Button(
#             main_frame, 
#             text="Step1 Select Command File", 
#             command=self.run_bash_command,
#             bg="#4CAF50", 
#             fg="white",
#             font=("Arial", 12, "bold"), 
#             width=28, 
#             height=2,
#             cursor="hand2"
#         )
#         bash_button.pack(pady=8)
        
#         # 查看PCD文件的按钮
#         pcd_button = tk.Button(
#             main_frame, 
#             text="Step2 Select point cloud file", 
#             command=self.view_pcd_file,
#             bg="#2196F3", 
#             fg="white",
#             font=("Arial", 12,"bold"), 
#             width=28, 
#             height=2,
#             cursor="hand2"
#         )
#         pcd_button.pack(pady=8)
        
#         # 状态标签
#         self.status_label = tk.Label(
#             main_frame, 
#             text="就绪 - 选择要执行的操作",
#             fg="gray",
#             font=("Arial", 10)
#         )
#         self.status_label.pack(pady=15)
    
#     def check_pcl_viewer(self):
#         """检查pcl_viewer是否可用"""
#         try:
#             result = subprocess.run(
#                 ["which", "pcl_viewer"], 
#                 capture_output=True, 
#                 text=True
#             )
#             if result.returncode != 0:
#                 self.status_label.config(
#                     text="警告: pcl_viewer 未安装", 
#                     fg="orange"
#                 )
#         except:
#             pass
    
#     def run_bash_command(self):
#         """运行bash命令，传入文件路径作为参数"""
#         try:
#             # 选择文件
#             file_path = filedialog.askopenfilename(
#                 title="选择bag",
#                 filetypes=[("bag文件", "*.bag"),("所有文件", "*.*")]
#             )
            
#             if not file_path:
#                 self.status_label.config(text="已取消选择文件")
#                 return
            
#             # 这里替换为你的实际bash命令
#             # 示例：使用系统自带的file命令
#             bash_command = "./run_bag2pcd"  # 修改为你的命令路径
            
#             # 检查命令是否存在
#             result = subprocess.run(["which", bash_command], capture_output=True)
#             if result.returncode != 0:
#                 messagebox.showerror("错误", f"命令不存在: {bash_command}")
#                 return
            
#             self.status_label.config(text="运行命令中...", fg="blue")
#             self.root.update()
            
#             # 运行命令
#             process = subprocess.run(
#                 [bash_command, file_path],
#                 capture_output=True,
#                 text=True,
#                 timeout=30
#             )
            
#             if process.returncode == 0:
#                 messagebox.showinfo("成功", f"命令执行成功！\n输出: {process.stdout}")
#                 self.status_label.config(
#                     text=f"成功处理: {os.path.basename(file_path)}", 
#                     fg="green"
#                 )
#             else:
#                 messagebox.showerror("错误", f"命令执行失败:\n{process.stderr}")
#                 self.status_label.config(text="命令执行失败", fg="red")
                
#         except subprocess.TimeoutExpired:
#             messagebox.showerror("错误", "命令执行超时")
#             self.status_label.config(text="命令执行超时", fg="red")
#         except Exception as e:
#             messagebox.showerror("错误", f"执行错误: {str(e)}")
#             self.status_label.config(text=f"错误: {str(e)}", fg="red")
    
#     def view_pcd_file(self):
#         """使用pcl_viewer查看PCD文件"""
#         try:
#             file_path = filedialog.askopenfilename(
#                 title="选择PCD文件",
#                 filetypes=[("PCD文件", "*.pcd"), ("所有文件", "*.*")]
#             )
            
#             if not file_path:
#                 self.status_label.config(text="已取消选择文件")
#                 return
            
#             if not os.path.exists(file_path):
#                 messagebox.showerror("错误", f"文件不存在: {file_path}")
#                 return
            
#             self.status_label.config(text="启动PCL查看器...", fg="blue")
#             self.root.update()
            
#             # 启动pcl_viewer（后台运行）
#             subprocess.Popen(["pcl_viewer", file_path])
            
#             self.status_label.config(
#                 text=f"正在查看: {os.path.basename(file_path)}", 
#                 fg="green"
#             )
            
#         except FileNotFoundError:
#             messagebox.showerror(
#                 "错误", 
#                 "pcl_viewer 未安装！\n\n安装命令:\n"
#                 "Ubuntu/Debian: sudo apt install pcl-tools\n"
#                 "CentOS/RHEL: sudo yum install pcl-tools\n"
#                 "Fedora: sudo dnf install pcl-tools"
#             )
#             self.status_label.config(text="pcl_viewer 未安装", fg="red")
#         except Exception as e:
#             messagebox.showerror("错误", f"启动失败: {str(e)}")
#             self.status_label.config(text=f"启动错误: {str(e)}", fg="red")

# def main():
#     try:
#         root = tk.Tk()
#         app = PCDViewerGUI(root)
#         root.mainloop()
#     except ImportError as e:
#         print(f"错误: 缺少必要的库 - {e}")
#         print("请安装 Tkinter:")
#         print("Ubuntu/Debian: sudo apt install python3-tk")
#         print("CentOS/RHEL: sudo yum install tkinter")
#         sys.exit(1)
#     except Exception as e:
#         print(f"程序错误: {e}")
#         sys.exit(1)

# if __name__ == "__main__":
#     main()
#!/usr/bin/env python3
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import subprocess
import os
import sys

class PCDViewerGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("PointCloud Viewer-rofly")
        self.root.geometry("900x800")
        self.root.resizable(False, False)
        
        # 存储选择的文件路径
        self.bag_file_path = ""
        self.pcd_file_path = ""
        
        # 尝试设置图标
        self.set_icon()
        
        self.setup_ui()
        
        # 检查pcl_viewer是否可用
        self.check_pcl_viewer()
    
    def set_icon(self):
        """尝试设置应用程序图标"""
        try:
            # 尝试从常见路径加载图标
            icon_paths = [
                '/usr/share/icons/hicolor/48x48/apps/reddit_icon.png'
                # '/usr/share/pixmaps/',
                # os.path.join(os.path.dirname(__file__), 'reddit_icon.png'),
                # os.path.join(os.path.dirname(__file__), 'icon.xbm')
            ]
            
            for path in icon_paths:
                if os.path.exists(path):
                    if path.endswith('.xbm'):
                        self.root.iconbitmap(path)
                    else:
                        photo = tk.PhotoImage(file=path)
                        self.root.iconphoto(False, photo)
                    break
        except:
            pass  # 图标设置失败不影响主要功能
    
    def setup_ui(self):
        """设置用户界面"""
        # 主框架
        main_frame = tk.Frame(self.root, padx=25, pady=25)
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # 标题
        title_label = tk.Label(main_frame, text="PointCloud Viewer", 
                              font=("Arial", 18, "bold"))
        title_label.pack(pady=(0, 20))
        
        # 步骤1框架
        step1_frame = tk.LabelFrame(main_frame, text="步骤1: 转换BAG文件", padx=10, pady=10, font=("Arial", 18, "bold"))
        step1_frame.pack(fill=tk.X, pady=10)
        
        # 步骤1 - 选择文件按钮
        self.step1_select_btn = tk.Button(
            step1_frame, 
            text="选择BAG文件", 
            command=self.select_bag_file,
            bg="#4CAF50", 
            fg="white",
            font=("Arial", 12, "bold"), 
            width=15,
            cursor="hand2"
        )
        self.step1_select_btn.grid(row=0, column=0, padx=5, pady=5)
        
        # 步骤1 - 文件路径显示
        self.bag_path_label = tk.Label(
            step1_frame, 
            text="未选择文件",
            fg="gray",
            font=("Arial", 12),
            wraplength=300,
            justify=tk.LEFT
        )
        self.bag_path_label.grid(row=0, column=1, padx=10, pady=5, sticky="w")
        
        # 步骤1 - 确认运行按钮
        self.step1_run_btn = tk.Button(
            step1_frame, 
            text="确认运行转换", 
            command=self.run_bash_command,
            bg="#726B04", 
            fg="white",
            font=("Arial", 12, "bold"), 
            width=15,
            cursor="hand2",
            state=tk.DISABLED  # 初始禁用
        )
        self.step1_run_btn.grid(row=1, column=0, padx=5, pady=5)
        
        # 步骤1 - 状态显示
        self.step1_status_label = tk.Label(
            step1_frame, 
            text="等待选择文件",
            fg="gray",
            font=("Arial", 12)
        )
        self.step1_status_label.grid(row=1, column=1, padx=10, pady=5, sticky="w")
        
        # 分隔线
        separator = ttk.Separator(main_frame, orient='horizontal')
        separator.pack(fill=tk.X, pady=15)
        
        # 步骤2框架
        step2_frame = tk.LabelFrame(main_frame, text="步骤2: 查看PCD文件", padx=10, pady=10, font=("Arial", 18, "bold"))
        step2_frame.pack(fill=tk.X, pady=10)
        
        # 步骤2 - 选择文件按钮
        self.step2_select_btn = tk.Button(
            step2_frame, 
            text="选择PCD文件", 
            command=self.select_pcd_file,
            bg="#2196F3", 
            fg="white",
            font=("Arial", 12, "bold"), 
            width=15,
            cursor="hand2"
        )
        self.step2_select_btn.grid(row=0, column=0, padx=5, pady=5)
        
        # 步骤2 - 文件路径显示
        self.pcd_path_label = tk.Label(
            step2_frame, 
            text="未选择文件",
            fg="gray",
            font=("Arial", 12),
            wraplength=300,
            justify=tk.LEFT
        )
        self.pcd_path_label.grid(row=0, column=1, padx=10, pady=5, sticky="w")
        
        # 步骤2 - 确认运行按钮
        self.step2_run_btn = tk.Button(
            step2_frame, 
            text="确认查看PCD", 
            command=self.view_pcd_file,
            bg="#771C87", 
            fg="white",
            font=("Arial", 12, "bold"), 
            width=15,
            cursor="hand2",
            state=tk.DISABLED  # 初始禁用
        )
        self.step2_run_btn.grid(row=1, column=0, padx=5, pady=5)
        
        # 步骤2 - 状态显示
        self.step2_status_label = tk.Label(
            step2_frame, 
            text="等待选择文件",
            fg="gray",
            font=("Arial", 12)
        )
        self.step2_status_label.grid(row=1, column=1, padx=10, pady=5, sticky="w")
        
        # 全局状态标签
        self.status_label = tk.Label(
            main_frame, 
            text="就绪 - 请按照步骤操作",
            fg="gray",
            font=("Arial", 10)
        )
        self.status_label.pack(pady=15)
    
    def check_pcl_viewer(self):
        """检查pcl_viewer是否可用"""
        try:
            result = subprocess.run(
                ["which", "pcl_viewer"], 
                capture_output=True, 
                text=True
            )
            if result.returncode != 0:
                self.status_label.config(
                    text="警告: pcl_viewer 未安装", 
                    fg="orange"
                )
        except:
            pass
    
    def select_bag_file(self):
        """选择BAG文件"""
        try:
            file_path = filedialog.askopenfilename(
                title="选择BAG文件",
                filetypes=[("BAG文件", "*.bag"), ("所有文件", "*.*")]
            )
            
            if not file_path:
                self.bag_path_label.config(text="未选择文件", fg="gray")
                self.step1_run_btn.config(state=tk.DISABLED)
                self.step1_status_label.config(text="已取消选择", fg="gray")
                return
            
            self.bag_file_path = file_path
            filename = os.path.basename(file_path)
            
            # 更新界面显示
            self.bag_path_label.config(text=f"{filename}\n路径: {file_path}", fg="black")
            self.step1_run_btn.config(state=tk.NORMAL)
            self.step1_status_label.config(text="文件已选择，点击确认运行", fg="blue")
            self.status_label.config(text="BAG文件已选择，点击确认运行转换", fg="blue")
            
        except Exception as e:
            messagebox.showerror("错误", f"选择文件时出错: {str(e)}")
    
    def select_pcd_file(self):
        """选择PCD文件"""
        try:
            file_path = filedialog.askopenfilename(
                title="选择PCD文件",
                filetypes=[("PCD文件", "*.pcd"), ("所有文件", "*.*")]
            )
            
            if not file_path:
                self.pcd_path_label.config(text="未选择文件", fg="gray")
                self.step2_run_btn.config(state=tk.DISABLED)
                self.step2_status_label.config(text="已取消选择", fg="gray")
                return
            
            self.pcd_file_path = file_path
            filename = os.path.basename(file_path)
            
            # 更新界面显示
            self.pcd_path_label.config(text=f"{filename}\n路径: {file_path}", fg="black")
            self.step2_run_btn.config(state=tk.NORMAL)
            self.step2_status_label.config(text="文件已选择，点击确认查看", fg="blue")
            self.status_label.config(text="PCD文件已选择，点击确认查看", fg="blue")
            
        except Exception as e:
            messagebox.showerror("错误", f"选择文件时出错: {str(e)}")
    
    def run_bash_command(self):
        """运行bash命令，传入文件路径作为参数"""
        if not self.bag_file_path:
            messagebox.showerror("错误", "请先选择BAG文件")
            return
            
        try:
            # 这里替换为你的实际bash命令
            bash_command = "/home/fast/run_bag2pcd.sh"  # 修改为你的命令路径
            
            # 检查命令是否存在
            if not os.path.exists(bash_command):
                # 尝试在系统PATH中查找
                result = subprocess.run(["which", bash_command], capture_output=True)
                if result.returncode != 0:
                    messagebox.showerror("错误", f"命令不存在: {bash_command}")
                    return
            
            self.step1_status_label.config(text="运行命令中...", fg="blue")
            self.step1_run_btn.config(state=tk.DISABLED)
            self.status_label.config(text="正在转换BAG文件...", fg="blue")
            self.root.update()
            
            # 运行命令
            process = subprocess.run(
                [bash_command, self.bag_file_path],
                capture_output=True,
                text=True,
                timeout=60  # 增加超时时间
            )
            
            if process.returncode == 0:
                messagebox.showinfo("成功", "BAG文件转换成功！")
                self.step1_status_label.config(text="转换成功完成", fg="green")
                self.status_label.config(text="BAG文件转换成功", fg="green")
            else:
                error_msg = process.stderr if process.stderr else "未知错误"
                messagebox.showerror("错误", f"命令执行失败:\n{error_msg}")
                self.step1_status_label.config(text="转换失败", fg="red")
                self.status_label.config(text="BAG文件转换失败", fg="red")
                
        except subprocess.TimeoutExpired:
            messagebox.showerror("错误", "命令执行超时")
            self.step1_status_label.config(text="执行超时", fg="red")
            self.status_label.config(text="BAG文件转换超时", fg="red")
        except Exception as e:
            messagebox.showerror("错误", f"执行错误: {str(e)}")
            self.step1_status_label.config(text=f"错误: {str(e)}", fg="red")
            self.status_label.config(text=f"错误: {str(e)}", fg="red")
        finally:
            self.step1_run_btn.config(state=tk.NORMAL)
    
    def view_pcd_file(self):
        """使用pcl_viewer查看PCD文件"""
        if not self.pcd_file_path:
            messagebox.showerror("错误", "请先选择PCD文件")
            return
            
        try:
            if not os.path.exists(self.pcd_file_path):
                messagebox.showerror("错误", f"文件不存在: {self.pcd_file_path}")
                return
            
            self.step2_status_label.config(text="启动PCL查看器...", fg="blue")
            self.step2_run_btn.config(state=tk.DISABLED)
            self.status_label.config(text="正在启动PCL查看器...", fg="blue")
            self.root.update()
            
            # 启动pcl_viewer（后台运行）
            subprocess.Popen(["pcl_viewer", self.pcd_file_path])
            
            self.step2_status_label.config(text="PCL查看器已启动", fg="green")
            self.status_label.config(text="PCL查看器已启动", fg="green")
            
        except FileNotFoundError:
            messagebox.showerror(
                "错误", 
                "pcl_viewer 未安装！\n\n安装命令:\n"
                "Ubuntu/Debian: sudo apt install pcl-tools\n"
                "CentOS/RHEL: sudo yum install pcl-tools\n"
                "Fedora: sudo dnf install pcl-tools"
            )
            self.step2_status_label.config(text="pcl_viewer 未安装", fg="red")
            self.status_label.config(text="pcl_viewer 未安装", fg="red")
        except Exception as e:
            messagebox.showerror("错误", f"启动失败: {str(e)}")
            self.step2_status_label.config(text=f"启动错误: {str(e)}", fg="red")
            self.status_label.config(text=f"启动错误: {str(e)}", fg="red")
        finally:
            self.step2_run_btn.config(state=tk.NORMAL)

def main():
    try:
        root = tk.Tk()
        app = PCDViewerGUI(root)
        root.mainloop()
    except ImportError as e:
        print(f"错误: 缺少必要的库 - {e}")
        print("请安装 Tkinter:")
        print("Ubuntu/Debian: sudo apt install python3-tk")
        print("CentOS/RHEL: sudo yum install tkinter")
        sys.exit(1)
    except Exception as e:
        print(f"程序错误: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()