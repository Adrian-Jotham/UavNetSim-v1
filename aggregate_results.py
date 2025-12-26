import os
import re
import glob
from collections import defaultdict

def parse_summary(file_path):
    metrics = {}
    with open(file_path, 'r') as f:
        content = f.read()
        
        # Regex patterns for the metrics
        patterns = {
            'PDR': r'Packet Delivery Ratio \(PDR\): ([\d.]+) %',
            'Latency': r'Average E2E Latency: ([\d.]+) ms',
            'Throughput': r'Average Throughput: ([\d.]+) Kbps',
            'ConnectivityService': r'Connectivity Service \(Connected/Total Steps\): ([\d.]+) / ([\d.]+)',
            'RelayProximity': r'Avg Relay Proximity: ([\d.]+) m',
            'PathEfficiency': r'Path Efficiency \(Direct/Projected\): ([\d.]+)',
            'TotalDistance': r'Total Distance Traveled: ([\d.]+) m',
            'ConnectionDrops': r'Connection Drops: (\d+)'
        }
        
        for key, pattern in patterns.items():
            match = re.search(pattern, content)
            if match:
                if key == 'ConnectivityService':
                    connected = float(match.group(1))
                    total = float(match.group(2))
                    metrics['ConnRatio'] = (connected / total) * 100 if total > 0 else 0
                else:
                    metrics[key] = float(match.group(1))
                    
    return metrics

def aggregate_results():
    log_base = 'logs'
    directories = glob.glob(os.path.join(log_base, 'paper_study_*'))
    
    # Store results: scenario -> list of metric dicts
    results = defaultdict(list)
    
    print(f"Found {len(directories)} study directories.")
    
    for d in directories:
        summary_file = os.path.join(d, 'summary_drone_9.txt')
        if not os.path.exists(summary_file):
            continue
            
        # Determine scenario from directory name
        folder_name = os.path.basename(d)
        # Match the suffix after the timestamp (e.g., Sto-SIGMA-0.4)
        # Format: paper_study_SEED_TIMESTAMP_SCENARIO_NAME
        # We need to be careful. The timestamp is index 3.
        # But some folders might be paper_study_SEED_TIMESTAMP_Sto_SIGMA_0.4 (split via _)
        parts = folder_name.split('_')
        
        # Proper strategy: Find 'Sto-Greedy' or 'Sto-SIGMA' in the name
        start_idx = -1
        for i, part in enumerate(parts):
            if 'Sto-' in part:
               start_idx = i
               break
        
        if start_idx == -1: 
            # Fallback
            scenario_name = "_".join(parts[4:])
        else:
            scenario_name = "_".join(parts[start_idx:])

        # Consolidate legacy names
        if scenario_name == "Sto-Greedy":
            scenario_name = "Sto-Greedy-0.0"
        elif scenario_name == 'Sto-SIGMA':
            scenario_name = "Sto-SIGMA-0.4"
        elif scenario_name == 'Sto-SIGMA':
            scenario_name = "Sto-SIGMA-0.4"
        
        metrics = parse_summary(summary_file)
        if metrics:
            metrics['Seed'] = parts[2]
            results[scenario_name].append(metrics)

    if not results:
        print("No results found to aggregate.")
        return

    all_metrics = ['PDR', 'Latency', 'Throughput', 'ConnRatio', 'RelayProximity', 'PathEfficiency', 'TotalDistance', 'ConnectionDrops']
    
    print("\n" + "="*120)
    print(f"{'Metric':<25} | ", end="")
    
    sorted_scenarios = sorted(results.keys())
    for sc in sorted_scenarios:
        print(f"{sc:<18} | ", end="")
    print("\n" + "-"*120)
    
    for m in all_metrics:
        print(f"{m:<25} | ", end="")
        
        for sc in sorted_scenarios:
            runs = results[sc]
            vals = [r[m] for r in runs if m in r]
            avg = sum(vals) / len(vals) if vals else 0
            
            unit = ""
            if m in ['PDR', 'ConnRatio']: unit = "%"
            elif m == 'Latency': unit = "ms"
            elif m == 'Throughput': unit = "Kbps"
            elif m in ['RelayProximity', 'TotalDistance']: unit = "m"
            
            val_str = f"{avg:.2f}{unit}"
            print(f"{val_str:<18} | ", end="")
        print("")

    print("="*120)
    print("Sample Counts:")
    for sc in sorted_scenarios:
        print(f"  {sc}: {len(results[sc])} runs")
    print("="*120 + "\n")

if __name__ == "__main__":
    aggregate_results()
