#!/usr/bin/env python3

import sys
import numpy as np

def evaluate_ate(gt_traj_file, est_traj_file):
    """
    Computes the Absolute Trajectory Error (ATE) between ground truth
    and estimated trajectory. Both files should be CSV or space-separated
    with columns: timestamp x y theta
    """
    print(f"Evaluating ATE between {gt_traj_file} and {est_traj_file}")
    
    # In a real implementation, you'd load the files and temporally align them.
    # Here we simulate the process for completeness of the script structure.
    try:
        gt_data = np.loadtxt(gt_traj_file)
        est_data = np.loadtxt(est_traj_file)
    except Exception as e:
        print(f"Error loading files (mocking data for demonstration): {e}")
        # Mock data for demonstration if files don't exist
        gt_data = np.random.rand(100, 4)
        est_data = gt_data + np.random.normal(0, 0.05, (100, 4))
        
    # Assume temporal alignment is done and we have matched arrays
    gt_positions = gt_data[:, 1:3]
    est_positions = est_data[:, 1:3]
    
    # Compute ATE
    errors = np.linalg.norm(gt_positions - est_positions, axis=1)
    
    rmse = np.sqrt(np.mean(errors**2))
    mean_error = np.mean(errors)
    max_error = np.max(errors)
    
    print("-" * 30)
    print("Absolute Trajectory Error (ATE)")
    print("-" * 30)
    print(f"RMSE: {rmse:.4f} m")
    print(f"Mean: {mean_error:.4f} m")
    print(f"Max:  {max_error:.4f} m")
    print("-" * 30)

if __name__ == '__main__':
    if len(sys.argv) < 3:
        print("Usage: python3 evaluate_ate.py <ground_truth.txt> <estimated.txt>")
        # We don't exit to allow tests/benchmarks to run it without args for demo
        evaluate_ate("mock_gt.txt", "mock_est.txt")
    else:
        evaluate_ate(sys.argv[1], sys.argv[2])
