#!/usr/bin/env python3
import sys
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

def plot_telemetry(csv_file):
    # Read the tracking data
    try:
        df = pd.read_csv(csv_file)
    except Exception as e:
        print(f"Error reading {csv_file}: {e}")
        return

    # Check if we have enough data
    if len(df) < 100:
        print("Not enough data to plot. Need at least 100 epochs.")
        return

    # Create the figure for the Quad Plot
    fig1, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    fig1.suptitle(f'Tracking Telemetry Quad Plot: {csv_file}', fontsize=16)

    epochs = df['Epoch']

    # 1. I-Channel Scatter (Early, Prompt, Late)
    axs[0].scatter(epochs, df['Ei'], s=2, label='Early I', color='blue', alpha=0.6)
    axs[0].scatter(epochs, df['Pi'], s=2, label='Prompt I', color='green', alpha=0.8)
    axs[0].scatter(epochs, df['Li'], s=2, label='Late I', color='red', alpha=0.6)
    axs[0].set_ylabel('I Amplitude')
    axs[0].grid(True)
    axs[0].legend(loc='upper right')

    # 2. Q-Channel Scatter (Early, Prompt, Late)
    axs[1].scatter(epochs, df['Eq'], s=2, label='Early Q', color='blue', alpha=0.6)
    axs[1].scatter(epochs, df['Pq'], s=2, label='Prompt Q', color='green', alpha=0.8)
    axs[1].scatter(epochs, df['Lq'], s=2, label='Late Q', color='red', alpha=0.6)
    axs[1].set_ylabel('Q Amplitude')
    axs[1].grid(True)
    axs[1].legend(loc='upper right')

    # 3. Prompt I (Data Bits)
    axs[2].plot(epochs, df['Pi'], label='Prompt I (Data)', color='green', linewidth=1.5)
    axs[2].set_ylabel('Prompt I')
    axs[2].grid(True)

    # 4. Prompt Q (Phase Error Tracking)
    axs[3].plot(epochs, df['Pq'], label='Prompt Q (Error)', color='purple', linewidth=1.5)
    axs[3].set_ylabel('Prompt Q')
    axs[3].set_xlabel('Time (ms / Epochs)')
    axs[3].grid(True)

    plt.tight_layout()

    # Create the figure for the Eye Diagram
    # We fold the data over a 40ms window (2 GPS bits) to see the transitions clearly
    fig2, ax_eye = plt.subplots(figsize=(10, 6))
    fig2.suptitle(f'Prompt I Eye Diagram (40ms Fold): {csv_file}', fontsize=16)

    # Ignore the first 300 ms to ensure the PLL is fully locked and stable
    pi_locked = df['Pi'][300:].values
    
    window_size = 40 # 40 epochs = 40 ms = 2 bit periods
    
    # Plot overlapping 40ms segments
    for i in range(0, len(pi_locked) - window_size, 20):
        segment = pi_locked[i:i+window_size]
        ax_eye.plot(range(window_size), segment, color='blue', alpha=0.15)

    ax_eye.axhline(0, color='black', linewidth=1)
    ax_eye.set_xlabel('Folded Time (ms)')
    ax_eye.set_ylabel('Prompt I Amplitude')
    ax_eye.grid(True)

def plot_iq_scatter(csv_file):
    import pandas as pd
    import matplotlib.pyplot as plt

    df = pd.read_csv(csv_file)
    
    # Ignore the first 300 epochs to allow the PLL to settle into steady-state
    if len(df) > 300:
        df = df.iloc[300:]
    
    fig, ax = plt.subplots(figsize=(10, 10))
    fig.suptitle(f'Early / Prompt / Late I/Q scatter: {csv_file}', fontsize=16)

    # Plot Late and Early first so Prompt overlays them
    ax.scatter(df['Li'], df['Lq'], s=2, label='Late', color='tab:green', alpha=0.8)
    ax.scatter(df['Ei'], df['Eq'], s=2, label='Early', color='tab:orange', alpha=0.8)
    ax.scatter(df['Pi'], df['Pq'], s=2, label='Prompt', color='tab:blue', alpha=0.8)

    ax.set_xlabel('I (k)')
    ax.set_ylabel('Q (k)')
    ax.axhline(0, color='black', linewidth=0.5)
    ax.axvline(0, color='black', linewidth=0.5)
    ax.grid(True)
    ax.legend(loc='upper right')

    # Force square aspect ratio so phase angles are visually accurate
    ax.set_aspect('equal', adjustable='datalim')

# You can call this alongside the quad plot in your main block:
# plot_iq_scatter(sys.argv[1])

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <tracking_prnXX.csv>")
        sys.exit(1)
    
    plot_telemetry(sys.argv[1])
    plot_iq_scatter(sys.argv[1])
    plt.show()