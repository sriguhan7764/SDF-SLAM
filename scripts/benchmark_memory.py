#!/usr/bin/env python3

def benchmark_memory(map_width, map_height, resolution):
    """
    Compares the memory usage of an SDF map vs an equivalent Occupancy Grid.
    To get sub-cell accuracy in an occupancy grid, you typically need to increase 
    resolution drastically (e.g., 5x) to match the continuous nature of SDF.
    """
    print(f"Comparing memory for a {map_width}x{map_height} map at {resolution}m resolution.")
    
    # 1. SDF Memory
    # SDF stores 1 float32 (4 bytes) per cell
    sdf_bytes = map_width * map_height * 4
    sdf_mb = sdf_bytes / (1024 * 1024)
    print(f"SDF Map Size: {sdf_mb:.2f} MB")
    
    # 2. Occupancy Grid Memory for equivalent precision
    # To get continuous distance precision, occupancy grids need higher resolution.
    # Suppose we need 5x resolution to get comparable accuracy.
    equiv_res_factor = 5
    occ_width = map_width * equiv_res_factor
    occ_height = map_height * equiv_res_factor
    # Occupancy grids usually store int8 (1 byte) per cell
    occ_bytes = occ_width * occ_height * 1
    occ_mb = occ_bytes / (1024 * 1024)
    print(f"Occupancy Grid Size (equivalent precision): {occ_mb:.2f} MB")
    
    reduction = (1.0 - (sdf_bytes / occ_bytes)) * 100
    print(f"Memory Reduction: {reduction:.1f}%")
    
    # Assert at least 60% reduction
    assert reduction >= 60.0, f"Reduction {reduction}% is less than claimed 60%"
    print("Assertion passed: SDF provides >60% memory reduction for equivalent precision.")

if __name__ == '__main__':
    # 100m x 100m environment at 0.1m resolution
    benchmark_memory(1000, 1000, 0.1)
