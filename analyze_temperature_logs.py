#!/usr/bin/env python3
"""
温度ログ分析スクリプト
temperature_logs/ ディレクトリ内のログを分析して異常なモーターを特定
"""

import json
import csv
from pathlib import Path
from collections import defaultdict
from datetime import datetime


def analyze_temperature_logs(log_dir="temperature_logs"):
    """温度ログを分析"""
    log_path = Path(log_dir)

    if not log_path.exists():
        print(f"❌ ログディレクトリが見つかりません: {log_dir}")
        return

    # CSVファイルから時系列データを読み込み
    csv_file = log_path / "temperature_events.csv"
    if not csv_file.exists():
        print(f"❌ CSVファイルが見つかりません: {csv_file}")
        return

    print("=" * 80)
    print("温度ログ分析")
    print("=" * 80)
    print()

    # 統計情報を収集
    motor_warnings = defaultdict(int)
    motor_overheats = defaultdict(int)
    motor_temps = defaultdict(list)
    total_events = 0
    warning_count = 0
    overheat_count = 0

    # CSVから読み込み
    with open(csv_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            total_events += 1
            event_type = row['event_type']
            max_temp_motor = row['max_temp_motor']
            max_temp = float(row['max_temp'])

            if event_type == 'warning':
                warning_count += 1
                motor_warnings[max_temp_motor] += 1
            elif event_type == 'overheat':
                overheat_count += 1
                motor_overheats[max_temp_motor] += 1

            motor_temps[max_temp_motor].append(max_temp)

    # JSONファイルから詳細データを読み込み
    json_files = sorted(log_path.glob("*.json"))

    print(f"📊 サマリー")
    print(f"  - 総イベント数: {total_events}件")
    print(f"  - 温度警告: {warning_count}件")
    print(f"  - オーバーヒート停止: {overheat_count}件")
    print(f"  - 詳細ログファイル数: {len(json_files)}件")
    print()

    # モーターごとの統計
    print("=" * 80)
    print("モーターごとの統計")
    print("=" * 80)
    print()

    all_motors = set(motor_warnings.keys()) | set(motor_overheats.keys())
    if not all_motors:
        print("✅ イベントなし（すべて正常）")
    else:
        for motor in sorted(all_motors, key=lambda m: motor_warnings[m] + motor_overheats[m], reverse=True):
            motor_name = motor.split(':')[-1] if ':' in motor else motor
            warns = motor_warnings[motor]
            overheats = motor_overheats[motor]
            temps = motor_temps[motor]
            avg_temp = sum(temps) / len(temps) if temps else 0
            max_temp_recorded = max(temps) if temps else 0

            print(f"🔥 {motor_name}")
            print(f"   警告: {warns}回, オーバーヒート: {overheats}回")
            print(f"   平均温度: {avg_temp:.1f}°C, 最高温度: {max_temp_recorded:.1f}°C")

            if warns + overheats > 3:
                print(f"   ⚠️  頻繁に問題が発生 → センサー不良またはオーバーワークの可能性")
            print()

    # 問題のあるモーターの推奨
    print("=" * 80)
    print("推奨アクション")
    print("=" * 80)
    print()

    frequent_problem_motors = [
        motor.split(':')[-1] if ':' in motor else motor
        for motor, count in motor_warnings.items()
        if count > 2
    ]

    if frequent_problem_motors:
        print("🚫 以下のモーターは温度センサー不良の可能性があります:")
        print("   ブラックリストに追加することを推奨します:")
        print()
        print(f"   ignored_temp_motors:")
        for motor in frequent_problem_motors:
            print(f"     - {motor}")
        print()

    # 最新のイベント詳細を表示
    if json_files:
        print("=" * 80)
        print("最新イベントの詳細")
        print("=" * 80)
        print()

        latest_file = json_files[-1]
        with open(latest_file, 'r', encoding='utf-8') as f:
            latest_event = json.load(f)

        print(f"📄 ファイル: {latest_file.name}")
        print(f"⏰ 時刻: {latest_event['timestamp']}")
        print(f"🔥 イベント: {latest_event['event_type']}")
        print(f"🌡️  最高温度: {latest_event['max_temperature']}°C ({latest_event['max_temp_motor']})")
        print()

        print("全モーターの温度:")
        for motor_id, temp in latest_event['all_motors'].items():
            motor_name = motor_id.split(':')[-1] if ':' in motor_id else motor_id
            if motor_id in latest_event['invalid_temperatures']:
                reason = latest_event['invalid_temperatures'][motor_id]['reason']
                print(f"  ❌ {motor_name}: {temp}°C ({reason})")
            else:
                print(f"  ✅ {motor_name}: {temp}°C")
        print()

    print("=" * 80)
    print("詳細なJSONログを確認するには:")
    print(f"  ls -ltr {log_dir}/*.json")
    print("=" * 80)


if __name__ == "__main__":
    analyze_temperature_logs()
