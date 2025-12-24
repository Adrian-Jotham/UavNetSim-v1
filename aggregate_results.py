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
        # Format: logs/paper_study_SEED_TIMESTAMP_SCENARIO
        folder_name = os.path.basename(d)
        parts = folder_name.split('_')
        if len(parts) < 5: continue
        
        scenario = parts[-1] # e.g., Sto-Greedy or Sto-SIGMA
        
        metrics = parse_summary(summary_file)
        if metrics:
            metrics['Seed'] = parts[2]
            results[scenario].append(metrics)

    if not results:
        print("No results found to aggregate.")
        return

    # Average the metrics for each scenario
    summary_table = {}
    
    all_metrics = ['PDR', 'Latency', 'Throughput', 'ConnRatio', 'RelayProximity', 'PathEfficiency', 'TotalDistance', 'ConnectionDrops']
    
    print("\n" + "="*80)
    print(f"{'Metric':<25} | {'Greedy (Avg)':<15} | {'SIGMA (Avg)':<15} | {'Delta':<10}")
    print("-" * 80)
    
    # We want to specifically compare Greedy vs SIGMA
    # Extract categories
    greedy_runs = results.get('Sto-Greedy', [])
    sigma_run_key = 'Sto-SIGMA' if 'Sto-SIGMA' in results else None
    # Flexible catch for other names if changed
    if not sigma_run_key:
        for k in results.keys():
            if 'SIGMA' in k:
                sigma_run_key = k
                break
                
    sigma_runs = results.get(sigma_run_key, [])
    
    for m in all_metrics:
        g_vals = [r[m] for r in greedy_runs if m in r]
        s_vals = [r[m] for r in sigma_runs if m in r]
        
        g_avg = sum(g_vals) / len(g_vals) if g_vals else 0
        s_avg = sum(s_vals) / len(s_vals) if s_vals else 0
        delta = s_avg - g_avg
        
        # Formatting
        unit = ""
        if m in ['PDR', 'ConnRatio']: unit = "%"
        elif m == 'Latency': unit = "ms"
        elif m == 'Throughput': unit = "Kbps"
        elif m in ['RelayProximity', 'TotalDistance']: unit = "m"
        
        g_str = f"{g_avg:.2f}{unit}"
        s_str = f"{s_avg:.2f}{unit}"
        d_str = f"{delta:+.2f}"
        
        print(f"{m:<25} | {g_str:<15} | {s_str:<15} | {d_str:<10}")

    print("="*80)
    print(f"Total Seeds Processed: {len(greedy_runs)} Greedy, {len(sigma_runs)} SIGMA")
    print("="*80 + "\n")

if __name__ == "__main__":
    aggregate_results()
