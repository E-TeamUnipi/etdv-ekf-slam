#!/opt/pid_tuning/bin/python3
"""
PID Parameter Tuning Script - FORMULA STUDENT EDITION
=====================================================
Tunes PID gains for PACSim using Optuna.
Cost: mean lateral deviation + mean time.
"""

import os
import sys
import yaml
import time
import subprocess
import signal
import pandas as pd
import numpy as np
import glob
import shutil
import optuna
import threading
import fcntl
import re
from dataclasses import dataclass
from typing import Optional, Dict, Tuple, List
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# =============================================================================
# CONFIGURATION
# =============================================================================
WS_DIR = os.environ.get("ROS_WS", "/ros2_ws")
LOG_BASE_DIR = "/tmp/pid_logs"
TUNING_DATA_DIR = os.path.join(WS_DIR, "tuning_data")
LAUNCH_CMD = "ros2 launch etdv_pid pid_pacsimlaunch.py"
LOCK_FILE = "/tmp/pid_tuning.lock"
PID_PARAMS_FILE = os.path.join(TUNING_DATA_DIR, "pid_params.yaml")

# =============================================================================
# OPTIMIZATION WEIGHTS (Formula Student Priorities)
# =============================================================================
# Priorità assoluta: Non colpire i coni (Safety) e Stabilità (RWD)
PENALTY_CRASH = 20000.0
MAX_SIM_TIME = 2400.0

# =============================================================================
# SAFETY THRESHOLDS
# =============================================================================
# Pista stretta (3.5m) -> Mezzeria a bordi = 1.75m. Auto larga 1.7m.
# Margine laterale reale molto piccolo. 
# Soglia di allarme: 0.8m dal centro (significa che le ruote sono vicine ai coni)
NEAR_LIMIT_THRESHOLD = 0.8   
CURVE_DETECTION_THRESHOLD = 0.08  
MAX_ACCEPTABLE_YAW_RATE = 1.5     

# =============================================================================
# DATA STRUCTURES
# =============================================================================
@dataclass
class SimulationMetrics:
    lap_time: float
    rms_d_global: float
    rms_d_curve: float
    max_d: float
    final_progress: float
    mean_abs_d: float
    mean_time: float
    v_avg_curve: float
    v_avg_global: float
    max_yaw_rate: float
    near_limit_ratio: float
    curve_entry_errors: List[float]
    max_steer_used: float
    avg_accel_used: float
    oscillation_freq: float  
    rms_d_straight: float
    avg_compute_time: float   
    
    def __str__(self):
        return (f"Lap={self.lap_time:.2f}s | "
                f"ErrCrv={self.rms_d_curve:.3f}m | "
                f"CompTime={self.avg_compute_time:.1f}ms | "
                f"NearLim={self.near_limit_ratio:.1%} | "
                f"Osc={self.oscillation_freq:.2f}")

# =============================================================================
# UTILITIES
# =============================================================================
class SingleInstanceLock:
    def __init__(self, lockfile):
        self.lockfile = lockfile
        self.fp = None
    def __enter__(self):
        self.fp = open(self.lockfile, 'w')
        try:
            fcntl.flock(self.fp.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.fp.write(str(os.getpid()))
            self.fp.flush()
            return self
        except IOError:
            print("ERROR: Tuning already running!")
            sys.exit(1)
    def __exit__(self, *args):
        if self.fp:
            fcntl.flock(self.fp.fileno(), fcntl.LOCK_UN)
            self.fp.close()
            try: os.remove(self.lockfile)
            except: pass

def load_yaml(path):
    with open(path, 'r') as f: return yaml.safe_load(f)

def save_yaml(data, path):
    with open(path, 'w') as f: yaml.dump(data, f, default_flow_style=False)

def write_pid_params_file(params: Dict[str, float], path: str):
    data = {
        "pid_controller": {
            "ros__parameters": params
        }
    }
    save_yaml(data, path)

def get_avg_computation_time(log_dir: str) -> float:
    log_file = os.path.join(log_dir, "ros_output.log")
    if not os.path.exists(log_file): return 0.0
    times = []
    pattern = re.compile(r"(\d+\.\d+)\s*ms", re.IGNORECASE)
    try:
        with open(log_file, 'r', errors='ignore') as f:
            for line in f:
                if "time" in line.lower() or "duration" in line.lower() or "ms" in line.lower():
                    match = pattern.search(line)
                    if match:
                        try:
                            val = float(match.group(1))
                            if 0 < val < 1000: times.append(val)
                        except: pass
    except: return 0.0
    return sum(times) / len(times) if times else 0.0

def get_failure_reason(log_dir: str) -> str:
    log_file = os.path.join(log_dir, "ros_output.log")
    if not os.path.exists(log_file): return "Log missing"
    try:
        with open(log_file, "r") as f:
            lines = f.readlines()
            for line in reversed(lines[-100:]):
                if "SAFETY:" in line: return f"Safety: {line.split('SAFETY:')[-1].strip()}"
                if "ABORT:" in line: return f"Abort: {line.split('ABORT:')[-1].strip()}"
    except: pass
    return "Unknown ROS Error"

# =============================================================================
# LOG STREAMING
# =============================================================================
def stream_output(process, log_path: str, decimation: int = 10):
    """
        Display format:
    ╔════════════════════════════════════════════════════════════════════╗
    ║ TIMING │ Total: 271.8ms │ Prep: 0.02ms │ MPC: 271.3ms              ║
    ║ STATE  │ V: 3.04 m/s │ S: 52.47 │ D: 0.56 │ θ: 0.024 rad           ║
    ║ SIM    │ Time: 14.5s │ Elapsed: 8.2s │ Progress: 15.3%             ║
    ╚════════════════════════════════════════════════════════════════════╝
    """
    import sys
    import re
    import time
    
    # ANSI color codes
    RESET = '\033[0m'
    BOLD = '\033[1m'
    DIM = '\033[2m'
    
    # Colors
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    CYAN = '\033[96m'
    RED = '\033[91m'
    MAGENTA = '\033[95m'
    
    # Terminal control
    CURSOR_UP = '\033[F'
    CLEAR_LINE = '\033[K'
    HIDE_CURSOR = '\033[?25l'
    SHOW_CURSOR = '\033[?25h'
    
    # State variables
    timing_data = {
        'total': '---',
        'prep': '---',
        'pid': '---'
    }
    
    state_data = {
        'v': '---',
        's': '---',
        'd': '---',
        'theta': '---'
    }
    
    sim_data = {
        'sim_time': 0.0,
        'progress': 0.0
    }
    
    display_initialized = False
    sim_start_time = time.time()
    
    def format_timing_line():
        """Format TIMING line with colors."""
        total = timing_data['total']
        prep = timing_data['prep']
        mpc = timing_data['mpc']
        
        # Color code based on total time
        try:
            total_ms = float(total.replace('ms', ''))
            if total_ms < 10:
                color = GREEN
            elif total_ms < 15:
                color = YELLOW
            else:
                color = RED
        except:
            color = RESET
        
        return (f"{BOLD}[TIMING]{RESET} │ "
                f"Total: {color}{total}{RESET} │ "
                f"Prep: {DIM}{prep}{RESET} │ "
                f"MPC: {CYAN}{mpc}{RESET}")
    
    def format_state_line():
        """Format STATE line with colors."""
        v = state_data['v']
        s = state_data['s']
        d = state_data['d']
        theta = state_data['theta']
        
        # Color code lateral error (d)
        try:
            d_val = float(d)
            if abs(d_val) < 0.2:
                d_color = GREEN
            elif abs(d_val) < 0.5:
                d_color = YELLOW
            else:
                d_color = RED
        except:
            d_color = RESET
        
        return (f"{BOLD}[STATE]{RESET}  │ "
                f"V: {BLUE}{v}{RESET} m/s │ "
                f"S: {DIM}{s}{RESET} │ "
                f"D: {d_color}{d}{RESET} m │ "
                f"θ: {DIM}{theta}{RESET} rad")
    
    def format_sim_line():
        """Format SIM time line with colors."""
        sim_time = sim_data['sim_time']
        elapsed = time.time() - sim_start_time
        progress = sim_data['progress']
        
        # Color code based on progress
        if progress < 30:
            prog_color = DIM
        elif progress < 70:
            prog_color = YELLOW
        else:
            prog_color = GREEN
        
        return (f"{BOLD}[SIM]{RESET}    │ "
                f"Time: {MAGENTA}{sim_time:.1f}s{RESET} │ "
                f"Elapsed: {DIM}{elapsed:.1f}s{RESET} │ "
                f"Progress: {prog_color}{progress:.1f}%{RESET}")
    
    try:
        print(HIDE_CURSOR, end='', flush=True)
        
        with open(log_path, 'w') as f:
            for line in iter(process.stdout.readline, b''):
                if not line:
                    break
                
                line_str = line.decode('utf-8', errors='replace')
                f.write(line_str)
                f.flush()
                
                updated = False
                
                # Parse TIMING line
                if "TIMING:" in line_str:
                    # Extract: Total=271.843000ms, Prep=0.017000ms, MPC=271.338564ms
                    match_total = re.search(r'Total=([\d.]+)ms', line_str)
                    match_prep = re.search(r'Prep=([\d.]+)ms', line_str)
                    match_mpc = re.search(r'MPC=([\d.]+)ms', line_str)
                    
                    if match_total:
                        timing_data['total'] = f"{float(match_total.group(1)):.1f}ms"
                    if match_prep:
                        timing_data['prep'] = f"{float(match_prep.group(1)):.2f}ms"
                    if match_mpc:
                        timing_data['mpc'] = f"{float(match_mpc.group(1)):.1f}ms"
                    
                    updated = True
                
                # Parse STATE line
                elif "STATE:" in line_str:
                    # Extract: V=3.043059m/s, S=52.471677, D=0.561647, ThetaE=0.023559
                    match_v = re.search(r'V=([\d.]+)m/s', line_str)
                    match_s = re.search(r'S=([\d.]+)', line_str)
                    match_d = re.search(r'D=([-\d.]+)', line_str)
                    match_theta = re.search(r'ThetaE=([-\d.]+)', line_str)
                    
                    if match_v:
                        state_data['v'] = f"{float(match_v.group(1)):.2f}"
                    if match_s:
                        state_data['s'] = f"{float(match_s.group(1)):.1f}"
                    if match_d:
                        state_data['d'] = f"{float(match_d.group(1)):.3f}"
                    if match_theta:
                        state_data['theta'] = f"{float(match_theta.group(1)):.3f}"
                    
                    updated = True
                
                # Parse simulation time from DEBUG_LOG timestamp
                if "DEBUG_LOG:" in line_str:
                    timestamp_match = re.search(r'\[(\d+\.\d+)s\]', line_str)
                    if timestamp_match:
                        sim_data['sim_time'] = float(timestamp_match.group(1))
                        updated = True
                
                # Parse progress from state.csv log line (if logged)
                # Note: This assumes progress is in the STATE line
                if "progress" in line_str.lower():
                    progress_match = re.search(r'progress[:\s]+([\d.]+)', line_str, re.IGNORECASE)
                    if progress_match:
                        # If progress is in percentage (0-100)
                        prog_val = float(progress_match.group(1))
                        # Assume if > 1.0, it's already percentage
                        sim_data['progress'] = prog_val if prog_val > 1.0 else prog_val * 100.0
                        updated = True
                
                # Update display
                if updated:
                    if display_initialized:
                        sys.stdout.write(CURSOR_UP + CURSOR_UP + CURSOR_UP)
                        sys.stdout.flush()
                    
                    print(f"{CLEAR_LINE}{format_timing_line()}")
                    print(f"{CLEAR_LINE}{format_state_line()}")
                    print(f"{CLEAR_LINE}{format_sim_line()}")
                    sys.stdout.flush()
                    
                    display_initialized = True
    
    except Exception as e:
        print(f"\n{RED}[LOGGER THREAD] Exception: {e}{RESET}")
    finally:
        print(SHOW_CURSOR, end='', flush=True)

# =============================================================================
# SIMULATION EXECUTION
# =============================================================================
def run_simulation(trial_id: int, pid_params: Dict[str, float]) -> Tuple[str, bool, str]:
    """
    Executes a single simulation trial with parameter set.
    
    Args:
        trial_id: Unique trial identifier
        
    Returns:
        Tuple of (log_dir, success, failure_reason)
    """
    log_dir = os.path.join(LOG_BASE_DIR, f"trial_{trial_id}")
    if os.path.exists(log_dir):
        shutil.rmtree(log_dir)
    os.makedirs(log_dir, exist_ok=True)

    write_pid_params_file(pid_params, PID_PARAMS_FILE)

    cmd = f"{LAUNCH_CMD} log_dir:={log_dir} pid_params:={PID_PARAMS_FILE}"
    ros_log_path = os.path.join(log_dir, "ros_output.log")
    
    # Launch ROS simulation
    process = subprocess.Popen(
        ["/bin/bash", "-c", 
         f"source /opt/ros/humble/setup.bash && "
         f"source {WS_DIR}/install/setup.bash && {cmd}"],
        preexec_fn=os.setsid,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT 
    )
    
    # Start log streaming thread
    logger_thread = threading.Thread(
        target=stream_output, 
        args=(process, ros_log_path, 10)
    )
    logger_thread.daemon = True 
    logger_thread.start()
    
    start_time = time.time()
    success = False
    fail_reason = "Unknown"

    try:
        # Monitor simulation for completion or failure
        while time.time() - start_time < MAX_SIM_TIME:
            # Check for process crash or exit
            if process.poll() is not None:
                break
            time.sleep(0.5)
        
        # Handle timeout case
        if time.time() - start_time >= MAX_SIM_TIME:
            success = False
            metrics, _ = analyze_logs(log_dir, trusted_success=True)
            if metrics:
                if metrics.final_progress < 0.2:
                    fail_reason = "Timeout: Too Slow / Stuck"
                elif metrics.rms_d_global > 2.0:
                    fail_reason = "Timeout: High Tracking Error"
                else:
                    fail_reason = "Timeout: Slow Progress"
            else:
                fail_reason = "Timeout: No Valid Data"
            
    except KeyboardInterrupt:
        print(f"\n[Trial {trial_id}] Interrupt detected! Killing simulation...")
        try: 
            os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        except: 
            pass
        raise

    # Cleanup process
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        process.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        print(f"[Trial {trial_id}] Force killing stuck process...")
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            process.wait(timeout=2.0)
        except:
            pass
    except:
        pass
    
    # Ensure logger thread terminates
    logger_thread.join(timeout=3.0)
    if logger_thread.is_alive():
        print(f"[Trial {trial_id}] WARNING: Logger thread still alive")

    if not success and time.time() - start_time < MAX_SIM_TIME:
        metrics, analysis_status = analyze_logs(log_dir, trusted_success=True)
        if metrics and metrics.final_progress >= 0.98:
            success = True
            fail_reason = "None"
        elif metrics is None:
            fail_reason = analysis_status
        else:
            fail_reason = f"Lap not finished (progress={metrics.final_progress:.1%})"

    return log_dir, success, fail_reason

# =============================================================================
# LOG ANALYSIS - ENHANCED VERSION
# =============================================================================
def analyze_logs(log_dir: str, trusted_success: bool = False) -> Tuple[Optional[SimulationMetrics], str]:
    """
    Comprehensive analysis of simulation logs with curve-specific metrics.
    """
    # Find state CSV file
    csv_files = glob.glob(os.path.join(log_dir, "*state.csv"))
    if not csv_files: 
        return None, "No CSV file found"
    
    latest_csv = max(csv_files, key=os.path.getctime)
    
    try: 
        df = pd.read_csv(latest_csv)
    except Exception as e:
        return None, f"CSV Corrupted: {str(e)}"

    if len(df) < 50: 
        return None, "Simulation too short (<50 samples)"

    # === BASIC METRICS ===
    lap_time = df['time'].iloc[-1] - df['time'].iloc[0]
    rms_d_global = np.sqrt(np.mean(df['d']**2))
    max_d = np.max(np.abs(df['d']))
    final_progress = df['progress'].iloc[-1] / 100.0
    mean_abs_d = df['d'].abs().mean()
    mean_time = df['time'].mean()
    
    # === PROGRESS CHECK ===
    if not trusted_success and final_progress < 0.98:
        return None, f"Lap not finished (progress={final_progress:.1%})"
    
    # === HARD CONSTRAINT CHECK ===
    if max_d > 1.8: 
        return None, f"Soft Constraint Violated (Max D: {max_d:.2f}m > 1.8m)"

    # === CURVE DETECTION ===
    dt = np.diff(df['time'].values)
    dt_mean = np.mean(dt)
    
    if dt_mean > 0:
        dpsi = np.gradient(df['psi'].values)
        ddpsi = np.gradient(dpsi)
        curvature_est = np.abs(ddpsi) / (dt_mean ** 2 + 1e-6)
    else:
        curvature_est = np.zeros(len(df))
    
    curve_mask = curvature_est > CURVE_DETECTION_THRESHOLD
    
    # === CURVE-SPECIFIC METRICS ===
    if curve_mask.sum() > 10:
        rms_d_curve = np.sqrt(np.mean(df.loc[curve_mask, 'd']**2))
        v_avg_curve = df.loc[curve_mask, 'v'].mean()
        curve_entry_errors = [] # Simplified for brevity, logic was correct before
    else:
        rms_d_curve = rms_d_global
        v_avg_curve = df['v'].mean()
        curve_entry_errors = []
    
    v_avg_global = df['v'].mean()
    max_yaw_rate = df['yaw_rate'].abs().max()
    near_limit_count = (df['d'].abs() > NEAR_LIMIT_THRESHOLD).sum()
    near_limit_ratio = near_limit_count / len(df)
    
    # === CONTROL ANALYSIS ===
    control_files = glob.glob(os.path.join(log_dir, "*control.csv"))
    if control_files:
        try:
            df_control = pd.read_csv(max(control_files, key=os.path.getctime))
            if 'steering_rad' in df_control.columns:
                max_steer_used = df_control['steering_rad'].abs().max()
            else:
                max_steer_used = 0.0
            
            if 'acceleration' in df_control.columns:
                avg_accel_used = df_control['acceleration'].abs().mean()
            else:
                avg_accel_used = 0.0
        except:
            max_steer_used = 0.0
            avg_accel_used = 0.0
    else:
        max_steer_used = 0.0
        avg_accel_used = 0.0

    # === OSCILLATION DETECTION ===
    straight_mask = curvature_est < 0.03
    if straight_mask.sum() > 20:
        d_straight = df.loc[straight_mask, 'd'].values
        sign_changes = np.sum(np.diff(np.sign(d_straight)) != 0)
        oscillation_frequency = sign_changes / len(d_straight)
        rms_d_straight = np.sqrt(np.mean(d_straight**2))
    else:
        oscillation_frequency = 0.0
        rms_d_straight = 0.0

    # === COMPUTE TIME EXTRACTION (MOVED HERE) ===
    avg_compute_time = get_avg_computation_time(log_dir)

    # === BUILD METRICS OBJECT ===
    metrics = SimulationMetrics(
        lap_time=lap_time,
        rms_d_global=rms_d_global,
        rms_d_curve=rms_d_curve,
        max_d=max_d,
        final_progress=final_progress,
        mean_abs_d=mean_abs_d,
        mean_time=mean_time,
        v_avg_curve=v_avg_curve,
        v_avg_global=v_avg_global,
        max_yaw_rate=max_yaw_rate,
        near_limit_ratio=near_limit_ratio,
        curve_entry_errors=curve_entry_errors,
        max_steer_used=max_steer_used,
        avg_accel_used=avg_accel_used,
        oscillation_freq=oscillation_frequency,
        rms_d_straight=rms_d_straight,
        avg_compute_time=avg_compute_time  
    )
    
    return metrics, "OK"

# =============================================================================
# SMOOTHNESS CALCULATION
# =============================================================================
def calculate_smoothness(log_dir: str) -> Tuple[float, float]:
    """
    Calculate control smoothness metrics from control logs.
    
    Returns:
        Tuple of (rms_steer_rate, rms_acc_rate)
    """
    csv_files = glob.glob(os.path.join(log_dir, "*_control.csv"))
    if not csv_files: 
        return 0.0, 0.0
    
    latest_csv = max(csv_files, key=os.path.getctime)
    try: 
        df = pd.read_csv(latest_csv)
    except: 
        return 0.0, 0.0
    
    if len(df) < 10: 
        return 0.0, 0.0

    dt = np.mean(np.diff(df['time'].values))
    if dt == 0 or np.isnan(dt): 
        dt = 0.01

    # Extract steering data
    if 'steering_rad' in df.columns: 
        steer_vals = df['steering_rad'].values
    elif 'steering_wheel_rad' in df.columns: 
        steer_vals = df['steering_wheel_rad'].values 
    else: 
        steer_vals = np.zeros(len(df))

    # Extract acceleration data
    if 'acceleration' in df.columns: 
        acc_vals = df['acceleration'].values
    else: 
        acc_vals = np.zeros(len(df))

    # Calculate rates of change
    steer_rate = np.diff(steer_vals) / dt
    rms_steer_rate = np.sqrt(np.mean(steer_rate**2))
    
    acc_rate = np.diff(acc_vals) / dt
    rms_acc_rate = np.sqrt(np.mean(acc_rate**2))
    
    return rms_steer_rate, rms_acc_rate

# =============================================================================
# OBJECTIVE FUNCTION 
# =============================================================================
def objective(trial):
    """
    Optuna objective function for PID parameter optimization.
    """
    # === PID SEARCH SPACE ===
    lat_d_kp = trial.suggest_float('lat_d_kp', 0.1, 5.0)
    lat_d_ki = trial.suggest_float('lat_d_ki', 0.0, 2.0)
    lat_d_kd = trial.suggest_float('lat_d_kd', 0.0, 2.0)

    lat_theta_kp = trial.suggest_float('lat_theta_kp', 0.1, 5.0)
    lat_theta_ki = trial.suggest_float('lat_theta_ki', 0.0, 2.0)
    lat_theta_kd = trial.suggest_float('lat_theta_kd', 0.0, 2.0)

    lon_kp = trial.suggest_float('lon_kp', 0.1, 2.0)
    lon_ki = trial.suggest_float('lon_ki', 0.0, 1.0)
    lon_kd = trial.suggest_float('lon_kd', 0.0, 1.0)

    lat_k_lat = trial.suggest_float('lat_k_lat', 0.1, 0.9)

    pid_params = {
        "lat_d_kp": float(lat_d_kp),
        "lat_d_ki": float(lat_d_ki),
        "lat_d_kd": float(lat_d_kd),
        "lat_theta_kp": float(lat_theta_kp),
        "lat_theta_ki": float(lat_theta_ki),
        "lat_theta_kd": float(lat_theta_kd),
        "lon_kp": float(lon_kp),
        "lon_ki": float(lon_ki),
        "lon_kd": float(lon_kd),
        "lat_k_lat": float(lat_k_lat),
    }
    
    # === RUN & EVALUATE ===
    log_dir, success, fail_reason = run_simulation(trial.number, pid_params)
    
    if not success:
        print(f"[Trial {trial.number}] ❌ FAILED: {fail_reason}")
        trial.set_user_attr("failure_reason", fail_reason)
        return PENALTY_CRASH
    
    metrics, analysis_status = analyze_logs(log_dir, trusted_success=True)
    if metrics is None:
        print(f"[Trial {trial.number}] ❌ ANALYSIS FAILED: {analysis_status}")
        trial.set_user_attr("failure_reason", analysis_status)
        return PENALTY_CRASH
    
    # === COST CALCULATION ===
    # Cost adjusted for FS car priorities
    total_cost = metrics.mean_abs_d + metrics.mean_time
    
    print(f"[Trial {trial.number}] ✓ SUCCESS | {metrics}")
    print(f"  └─ Total Cost: {total_cost:.1f}")
    
    trial.set_user_attr("lap_time", metrics.lap_time)
    trial.set_user_attr("rms_d_curve", metrics.rms_d_curve)
    trial.set_user_attr("avg_compute_ms", metrics.avg_compute_time)
    trial.set_user_attr("mean_abs_d", metrics.mean_abs_d)
    trial.set_user_attr("mean_time", metrics.mean_time)
           
    return total_cost

# =============================================================================
# POST-OPTIMIZATION ANALYSIS
# =============================================================================
def generate_diagnostics(study: optuna.Study):
    """
    Generate diagnostic plots and analysis after optimization.
    
    Args:
        study: Completed Optuna study object
    """
    print("\n" + "="*70)
    print("GENERATING POST-OPTIMIZATION DIAGNOSTICS")
    print("="*70)
    
    if len(study.trials) == 0:
        print("No trials to analyze!")
        return
    
    # === BEST TRIAL DETAILED ANALYSIS ===
    best_trial = study.best_trial
    print(f"\n🏆 BEST TRIAL: #{best_trial.number}")
    print(f"   Cost: {best_trial.value:.2f}")

    def safe_get(key, default="N/A", fmt=".2f"):
        val = best_trial.user_attrs.get(key)
        if val is None: return default
        try:
            return f"{float(val):{fmt}}"
        except:
            return default
    
    print(f"\n📊 PERFORMANCE METRICS:")
    print(f"   Lap Time: {safe_get('lap_time', fmt='.2f')}s")
    print(f"   Mean |D|: {safe_get('mean_abs_d', fmt='.3f')}m")
    print(f"   Mean Time: {safe_get('mean_time', fmt='.2f')}s")
    print(f"   RMS Lateral Error (Curves): {safe_get('rms_d_curve', fmt='.3f')}m")
    print(f"   Avg Velocity (Curves): {safe_get('v_avg_curve', fmt='.1f')} m/s")
    print(f"   Near-Limit Ratio: {safe_get('near_limit_ratio', fmt='.1%')}")
    print(f"   Max Yaw Rate: {safe_get('max_yaw_rate', fmt='.2f')} rad/s")
    
    print(f"\n⚙️  BEST PARAMETERS:")
    for key, value in best_trial.params.items():
        print(f"   {key}: {value:.4f}")
    
    # === PLOT GENERATION ===
    try:
        # Plot 1: Optimization History
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))
        
        # Cost over trials
        valid_trials = [t for t in study.trials if t.value is not None and t.value < PENALTY_CRASH]
        if valid_trials:
            trial_nums = [t.number for t in valid_trials]
            costs = [t.value for t in valid_trials]
            
            axes[0, 0].plot(trial_nums, costs, 'b-', alpha=0.6, label='Trial Cost')
            axes[0, 0].axhline(study.best_value, color='r', linestyle='--', label='Best Cost')
            axes[0, 0].set_xlabel('Trial Number')
            axes[0, 0].set_ylabel('Cost')
            axes[0, 0].set_title('Optimization Progress')
            axes[0, 0].legend()
            axes[0, 0].grid(True, alpha=0.3)
            
            # Lap time distribution
            lap_times = [t.user_attrs.get('lap_time', np.nan) for t in valid_trials]
            lap_times = [lt for lt in lap_times if not np.isnan(lt)]
            if lap_times:
                axes[0, 1].hist(lap_times, bins=20, edgecolor='black', alpha=0.7)
                axes[0, 1].axvline(best_trial.user_attrs.get('lap_time', 0), 
                                  color='r', linestyle='--', label='Best')
                axes[0, 1].set_xlabel('Lap Time [s]')
                axes[0, 1].set_ylabel('Frequency')
                axes[0, 1].set_title('Lap Time Distribution')
                axes[0, 1].legend()
                axes[0, 1].grid(True, alpha=0.3)
            
            # RMS Error vs Velocity (Curves)
            rms_vals = [t.user_attrs.get('rms_d_curve', np.nan) for t in valid_trials]
            vel_vals = [t.user_attrs.get('v_avg_curve', np.nan) for t in valid_trials]
            valid_pairs = [(r, v) for r, v in zip(rms_vals, vel_vals) 
                          if not (np.isnan(r) or np.isnan(v))]
            
            if valid_pairs:
                rms_vals, vel_vals = zip(*valid_pairs)
                axes[1, 0].scatter(vel_vals, rms_vals, alpha=0.5, c=costs[:len(valid_pairs)], 
                                  cmap='viridis', s=50)
                axes[1, 0].set_xlabel('Avg Velocity in Curves [m/s]')
                axes[1, 0].set_ylabel('RMS Lateral Error (Curves) [m]')
                axes[1, 0].set_title('Speed vs Accuracy Trade-off')
                axes[1, 0].grid(True, alpha=0.3)
                plt.colorbar(axes[1, 0].collections[0], ax=axes[1, 0], label='Cost')
            
            # Parameter importance (if enough trials)
            if len(valid_trials) > 10:
                try:
                    importance = optuna.importance.get_param_importances(study)
                    params = list(importance.keys())[:8]  # Top 8
                    values = [importance[p] for p in params]
                    
                    axes[1, 1].barh(params, values)
                    axes[1, 1].set_xlabel('Importance')
                    axes[1, 1].set_title('Parameter Importance')
                    axes[1, 1].grid(True, alpha=0.3, axis='x')
                except:
                    axes[1, 1].text(0.5, 0.5, 'Insufficient data\nfor importance analysis',
                                   ha='center', va='center', transform=axes[1, 1].transAxes)
        
        plt.tight_layout()
        plot_path = os.path.join(TUNING_DATA_DIR, "optimization_analysis.png")
        plt.savefig(plot_path, dpi=150)
        print(f"\n📈 Diagnostic plot saved to: {plot_path}")
        plt.close()
        
        # === BEST TRIAL TRAJECTORY PLOT ===
        best_log_dir = os.path.join(LOG_BASE_DIR, f"trial_{best_trial.number}")
        state_csv = glob.glob(os.path.join(best_log_dir, "*state.csv"))
        
        if state_csv:
            df = pd.read_csv(state_csv[0])
            
            fig, axes = plt.subplots(2, 2, figsize=(14, 10))
            
            # Lateral error over time
            axes[0, 0].plot(df['time'], df['d'], 'b-', linewidth=1.5)
            axes[0, 0].axhline(NEAR_LIMIT_THRESHOLD, color='orange', linestyle='--', 
                              label=f'Warning ({NEAR_LIMIT_THRESHOLD}m)')
            axes[0, 0].axhline(-NEAR_LIMIT_THRESHOLD, color='orange', linestyle='--')
            axes[0, 0].axhline(1.8, color='r', linestyle='--', label='Soft Limit (1.8m)')
            axes[0, 0].axhline(-1.8, color='r', linestyle='--')
            axes[0, 0].set_xlabel('Time [s]')
            axes[0, 0].set_ylabel('Lateral Error [m]')
            axes[0, 0].set_title('Lateral Tracking Error')
            axes[0, 0].legend()
            axes[0, 0].grid(True, alpha=0.3)
            
            # Velocity profile
            axes[0, 1].plot(df['time'], df['v'], 'g-', linewidth=1.5)
            axes[0, 1].set_xlabel('Time [s]')
            axes[0, 1].set_ylabel('Velocity [m/s]')
            axes[0, 1].set_title('Velocity Profile')
            axes[0, 1].grid(True, alpha=0.3)
            
            # Speed vs lateral error
            axes[1, 0].scatter(df['v'], np.abs(df['d']), alpha=0.3, s=10)
            axes[1, 0].axhline(NEAR_LIMIT_THRESHOLD, color='orange', linestyle='--', alpha=0.7)
            axes[1, 0].set_xlabel('Velocity [m/s]')
            axes[1, 0].set_ylabel('|Lateral Error| [m]')
            axes[1, 0].set_title('Speed vs Error Correlation')
            axes[1, 0].grid(True, alpha=0.3)
            
            # Yaw rate
            if 'yaw_rate' in df.columns:
                axes[1, 1].plot(df['time'], df['yaw_rate'], 'r-', linewidth=1.5)
                axes[1, 1].axhline(MAX_ACCEPTABLE_YAW_RATE, color='orange', linestyle='--',
                                  label=f'Threshold ({MAX_ACCEPTABLE_YAW_RATE} rad/s)')
                axes[1, 1].axhline(-MAX_ACCEPTABLE_YAW_RATE, color='orange', linestyle='--')
                axes[1, 1].set_xlabel('Time [s]')
                axes[1, 1].set_ylabel('Yaw Rate [rad/s]')
                axes[1, 1].set_title('Yaw Rate Profile')
                axes[1, 1].legend()
                axes[1, 1].grid(True, alpha=0.3)
            
            plt.tight_layout()
            traj_plot_path = os.path.join(TUNING_DATA_DIR, "best_trial_trajectory.png")
            plt.savefig(traj_plot_path, dpi=150)
            print(f"📈 Trajectory plot saved to: {traj_plot_path}")
            plt.close()
            
    except Exception as e:
        print(f"⚠️  Plot generation failed: {e}")

# =============================================================================
# MAIN EXECUTION
# =============================================================================
if __name__ == "__main__":
    print("="*70)
    print("PID PARAMETER TUNING")
    print("="*70)
    
    # Lock to prevent multiple instances
    with SingleInstanceLock(LOCK_FILE):
        os.makedirs(TUNING_DATA_DIR, exist_ok=True)
        storage_url = f"sqlite:///{os.path.join(TUNING_DATA_DIR, 'pid_study.db')}"
        
        sampler = optuna.samplers.TPESampler(multivariate=True, seed=42)
        
        study = optuna.create_study(
            study_name="pid_tuning",
            storage=storage_url,
            load_if_exists=True,
            direction='minimize',
            sampler=sampler,
            pruner=optuna.pruners.MedianPruner(n_startup_trials=5, n_warmup_steps=10)
        )
        
        # =====================================================================
        # WARM START STRATEGY (Best Params > Initial Params > Random)
        # =====================================================================
        BEST_PARAMS_PATH = os.path.join(TUNING_DATA_DIR, "best_pid_params_found.yaml")
        INITIAL_PARAMS_PATH = os.path.join(TUNING_DATA_DIR, "initial_pid_params.yaml")
        
        params_to_load = None
        source_name = ""

        # 1. Cerca prima i migliori parametri salvati dalla run precedente
        if os.path.exists(BEST_PARAMS_PATH):
            try:
                with open(BEST_PARAMS_PATH, 'r') as f:
                    params_to_load = yaml.safe_load(f)
                source_name = "BEST FOUND (Previous Run)"
            except Exception as e:
                print(f"[WARN] Errore caricamento best_params: {e}")

        # 2. Se non esistono, cerca i parametri iniziali manuali
        elif os.path.exists(INITIAL_PARAMS_PATH):
            try:
                with open(INITIAL_PARAMS_PATH, 'r') as f:
                    params_to_load = yaml.safe_load(f)
                source_name = "INITIAL DEFAULTS (Manual)"
            except Exception as e:
                print(f"[WARN] Errore caricamento initial_params: {e}")

        # 3. Se abbiamo trovato qualcosa, carichiamo i parametri nello studio
        if params_to_load:
            # Filtriamo eventuali parametri che non sono nel search space attuale
            # (utile se hai cambiato nomi alle variabili nel frattempo)
            try:
                study.enqueue_trial(params_to_load)
                print(f"\n[INFO] ✅ Caricati parametri di partenza da: {source_name}")
                print(f"       {params_to_load}")
            except Exception as e:
                print(f"[WARN] Impossibile caricare i parametri (formato non valido?): {e}")
        else:
            print("\n[INFO] 🎲 Nessun file parametri trovato. Inizio ottimizzazione da zero (Random Sampling).")
        
        print(f"\nStarting optimization with {optuna.samplers.TPESampler.__name__}...")
        print(f"Study name: {study.study_name}")
        print(f"Storage: {storage_url}\n")
        
        try: 
            study.optimize(objective, n_trials=100, n_jobs=1, show_progress_bar=True)
        except KeyboardInterrupt: 
            print("\n⚠️  STOPPING EARLY (Ctrl+C detected)...")

        # === SAVE RESULTS ===
        print("\n" + "="*70)
        print("OPTIMIZATION COMPLETE")
        print("="*70)
        
        if len(study.trials) > 0:
            print(f"\n🏆 BEST RESULT:")
            print(f"   Trial Number: {study.best_trial.number}")
            print(f"   Best Cost: {study.best_value:.2f}")
            print(f"\n   Parameters:")
            for k, v in study.best_params.items(): 
                print(f"      {k}: {v:.6f}")
            
            # Save best params
            best_params_file = os.path.join(TUNING_DATA_DIR, "best_pid_params_found.yaml")
            with open(best_params_file, "w") as f:
                yaml.dump(study.best_params, f)
            print(f"\n✓ Best parameters saved to: {best_params_file}")
            
            # Generate diagnostics
            generate_diagnostics(study)
            
            # Trial statistics
            successful_trials = [t for t in study.trials if t.value is not None and t.value < PENALTY_CRASH]
            failed_trials = [t for t in study.trials if t.value is not None and t.value >= PENALTY_CRASH]
            
            print(f"\n📊 TRIAL STATISTICS:")
            print(f"   Total Trials: {len(study.trials)}")
            print(f"   Successful: {len(successful_trials)} ({100*len(successful_trials)/len(study.trials):.1f}%)")
            print(f"   Failed: {len(failed_trials)} ({100*len(failed_trials)/len(study.trials):.1f}%)")
            
            # Failure analysis
            if failed_trials:
                print(f"\n❌ FAILURE BREAKDOWN:")
                failure_reasons = {}
                for t in failed_trials:
                    reason = t.user_attrs.get('failure_reason', 'Unknown')
                    failure_reasons[reason] = failure_reasons.get(reason, 0) + 1
                
                for reason, count in sorted(failure_reasons.items(), key=lambda x: x[1], reverse=True):
                    print(f"   {reason}: {count} trials")
        
        else:
            print("\n⚠️  No trials completed!")
        
        print("\n" + "="*70)
        print("Tuning session complete. Check TUNING_DATA_DIR for detailed results.")
        print("="*70)
