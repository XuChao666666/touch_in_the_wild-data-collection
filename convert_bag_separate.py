#!/usr/bin/env python3  
  
import os  
import sys  # 别忘了导入 sys
import json  
import shutil  # =========== 新增：用于流式文件拷贝 ===========
import rosbag2_py  
from rclpy.serialization import deserialize_message  

# ================= 补充漏掉的导入模块 =================
try:  
    from rummy_tactile_msgs.msg import TactileInput  
except ImportError:  
    TactileInput = None  
    print("ERROR: rummy_tactile_msgs is not installed or TactileInput is unavailable.")  
    sys.exit(1)
# =====================================================

def extract_and_save_single_topic(bag_path, topic):  
    """处理单个话题并立即保存"""  
    times_str = []  
    values = []  
      
    reader = rosbag2_py.SequentialReader()  
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')  
    converter_options = rosbag2_py.ConverterOptions(  
        input_serialization_format='cdr',  
        output_serialization_format='cdr'  
    )  
    reader.open(storage_options, converter_options)  
  
    while reader.has_next():  
        msg_topic, msg_data, _ = reader.read_next()  
        if msg_topic == topic:  
            msg = deserialize_message(msg_data, TactileInput)  
            times_str.append(msg.local_time)  
            values.append(list(msg.data))  
  
    # 立即保存到临时文件  
    # 立即保存到临时文件 (存入 bag_path 内部，保持根目录整洁！)  
    temp_file = os.path.join(bag_path, f"{topic.replace('/', '_')}_temp.json")
    with open(temp_file, 'w') as f:
        json.dump({"times": times_str, "values": values}, f)  
      
    print(f"Saved {topic} data to {temp_file}")  
    return temp_file  
  
def main():
    # 1. 配置基础路径
    bag_path = "tactile_recording_20260404_151415"
    left_topic = "/tactile_input_left"
    right_topic = "/tactile_input_right"
    
    # 临时文件的基本名称
    left_name = f"{left_topic.replace('/', '_')}_temp.json"
    right_name = f"{right_topic.replace('/', '_')}_temp.json"
    
    # 2. 智能定位临时文件 (优先看根目录，再看子目录)
    # 检查根目录
    root_left = left_name
    root_right = right_name
    # 检查子目录
    sub_left = os.path.join(bag_path, left_name)
    sub_right = os.path.join(bag_path, right_name)

    # 确定最终使用的 temp 路径
    left_file = root_left if os.path.exists(root_left) else sub_left
    right_file = root_right if os.path.exists(root_right) else sub_right

    # 3. 检查文件是否存在
    if not os.path.exists(left_file) or not os.path.exists(right_file):
        print("⏳ 缓存文件不完整，开始执行数据提取...")
        # 如果缓存不全，调用提取函数（这里假设你已经定义了 extract_and_save_single_topic）
        # 提取时，我们统一存到 bag_path 里面，保持根目录整洁
        left_file = extract_and_save_single_topic(bag_path, left_topic)
        right_file = extract_and_save_single_topic(bag_path, right_topic)
    else:
        print(f"✅ 找到缓存文件:\n   - {left_file}\n   - {right_file}\n🚀 准备开始流式合并...")

    # 4. 执行合并过程
    out_json = os.path.join(bag_path, "tactile_recording_20260404_151415.json")
    
    with open(out_json, 'w') as f_out:
        f_out.write('{\n  "topic:/tactile_input_left": ')
        with open(left_file, 'r') as f_in:
            shutil.copyfileobj(f_in, f_out)
            
        f_out.write(',\n  "topic:/tactile_input_right": ')
        with open(right_file, 'r') as f_in:
            shutil.copyfileobj(f_in, f_out)
        f_out.write('\n}')

    # 5. 合并成功后，彻底清理掉这些 temp 文件
    os.remove(left_file)
    os.remove(right_file)
    
    print(f"\n🎉 任务完成！最终文件已存至: {out_json}")
    print("🧹 根目录中的临时文件已被自动清理。")

if __name__ == "__main__":
    main()