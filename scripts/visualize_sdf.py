#!/usr/bin/env python3

import sys
import yaml
import numpy as np
import matplotlib.pyplot as plt

def visualize_sdf(pgm_file, yaml_file):
    # Load metadata
    with open(yaml_file, 'r') as f:
        meta = yaml.safe_load(f)
    
    width = meta['width']
    height = meta['height']
    resolution = meta['resolution']
    
    # Load PGM
    with open(pgm_file, 'rb') as f:
        header = f.readline().decode('ascii').strip()
        assert header == 'P5'
        dims = f.readline().decode('ascii').strip()
        assert dims == f"{width} {height}"
        max_val = f.readline().decode('ascii').strip()
        assert max_val == '255'
        
        data = f.read()
    
    # Convert to numpy array
    img = np.frombuffer(data, dtype=np.uint8).reshape((height, width))
    
    # Convert back to approximate SDF values [-trunc, trunc] based on [0, 255]
    # In C++: pixel_val = (dist / trunc_dist * 127.0) + 128.0
    # Assuming trunc_dist was 0.5 (need to pass this or store in yaml)
    trunc_dist = 0.5
    sdf = (img.astype(float) - 128.0) / 127.0 * trunc_dist
    
    # Plot
    plt.figure(figsize=(10, 8))
    # We flip upside down to match ROS coordinate frame (origin bottom-left)
    plt.imshow(np.flipud(sdf), cmap='coolwarm', vmin=-trunc_dist, vmax=trunc_dist, 
               extent=[0, width*resolution, 0, height*resolution])
    plt.colorbar(label='Signed Distance (m)')
    
    # Draw zero-crossing (surface)
    plt.contour(np.flipud(sdf), levels=[0], colors='black', linewidths=1.5,
                extent=[0, width*resolution, 0, height*resolution])
    
    plt.title('SDF Map Visualization')
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.axis('equal')
    plt.show()

if __name__ == '__main__':
    if len(sys.argv) < 3:
        print("Usage: python3 visualize_sdf.py <map.pgm> <map.yaml>")
        sys.exit(1)
    visualize_sdf(sys.argv[1], sys.argv[2])
