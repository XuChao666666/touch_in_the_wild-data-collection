#!/usr/bin/env python3

import json
import os

def check_tactile_json(file_path, is_reference=False):
    """
    加载 JSON 并获取结构摘要
    """
    label = "【参考文件】" if is_reference else "【新生成文件】"
    print(f"\n正在解析 {label} : {file_path}")
    
    if not os.path.exists(file_path):
        print(f"❌ 错误: 文件不存在 -> {file_path}")
        return None

    try:
        with open(file_path, 'r') as f:
            data = json.load(f)
    except json.JSONDecodeError as e:
        print(f"❌ 错误: 不是合法的 JSON 格式 -> {e}")
        return None

    stats = {}
    expected_topics = ["topic:/tactile_input_left", "topic:/tactile_input_right"]
    
    for topic in expected_topics:
        if topic not in data:
            print(f"  ❌ 缺失顶级话题 '{topic}'")
            return None
            
        topic_data = data[topic]
        if "times" not in topic_data or "values" not in topic_data:
            print(f"  ❌ '{topic}' 缺失 'times' 或 'values' 字段")
            return None
        
        times_len = len(topic_data["times"])
        values_len = len(topic_data["values"])
        
        if times_len != values_len:
            print(f"  ❌ '{topic}' 数据内部不对齐! times({times_len}) != values({values_len})")
            return None
            
        # 获取单帧的数据长度（维度）
        frame_shape = len(topic_data["values"][0]) if values_len > 0 else 0
        stats[topic] = {"frames": times_len, "shape": frame_shape}
        print(f"  ✅ {topic} -> 帧数: {times_len}, 单帧维度: {frame_shape}")

    return stats

def run_validation(old_file, new_file):
    print("="*60)
    print(" 阶段 1: 读取并解析文件结构 ")
    print("="*60)
    
    old_stats = check_tactile_json(old_file, is_reference=True)
    new_stats = check_tactile_json(new_file, is_reference=False)

    if not old_stats or not new_stats:
        print("\n❌ 校验中止：文件读取或基础解析失败。")
        return

    print("\n" + "="*60)
    print(" 阶段 2: 跨文件结构对比 (新 vs 旧) ")
    print("="*60)
    
    is_structurally_sound = True
    for topic in old_stats.keys():
        old_shape = old_stats[topic]["shape"]
        new_shape = new_stats[topic]["shape"]
        
        if old_shape == new_shape:
            print(f"✅ {topic} 单帧维度一致 (长度: {new_shape})")
        else:
            print(f"❌ {topic} 单帧维度不一致! (旧: {old_shape}, 新: {new_shape})")
            is_structurally_sound = False

    print("\n" + "="*60)
    print(" 阶段 3: 新文件内部数据合理性检查 (左 vs 右) ")
    print("="*60)
    
    left_frames = new_stats["topic:/tactile_input_left"]["frames"]
    right_frames = new_stats["topic:/tactile_input_right"]["frames"]
    
    frame_diff = abs(left_frames - right_frames)
    max_frames = max(left_frames, right_frames)
    
    print(f"📊 左侧传感器帧数 : {left_frames}")
    print(f"📊 右侧传感器帧数 : {right_frames}")
    print(f"📉 左右帧数差异   : {frame_diff} 帧")
    
    # 设定一个宽容度，比如差异小于 2% 认为是合理的（传感器启动的时间差）
    threshold_percent = 0.02 
    is_reasonable = True
    
    if max_frames == 0:
        print("⚠️ 警告：新文件没有任何数据帧！")
        is_reasonable = False
    elif (frame_diff / max_frames) > threshold_percent:
        print(f"❌ 警告：左右帧数差异过大 (相差 {(frame_diff/max_frames)*100:.2f}%)，可能存在严重丢包或提取遗漏！")
        is_reasonable = False
    else:
        print("✅ 数据合理性检查通过：左右传感器帧数基本对齐，无明显差异。")

    print("\n" + "="*60)
    if is_structurally_sound and is_reasonable:
        print("🎉 最终结论：新代码生成的 JSON 结构正确，且提取的数据完整合理，没有任何问题！")
    else:
        print("⚠️ 最终结论：发现异常，请核对上方报错信息！")

if __name__ == "__main__":
    # 填入你要对比的两个文件的路径
    OLD_JSON_PATH = "tactile_recording_20260121_102938/tactile_recording_20260121_102938.json"   # 之前格式确认没问题的老 JSON
    NEW_JSON_PATH = "tactile_recording_20260404_151415/tactile_recording_20260404_151415.json" # 刚刚用新代码生成的 JSON
    
    run_validation(OLD_JSON_PATH, NEW_JSON_PATH)