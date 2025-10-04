import pandas as pd
import numpy as np
from sklearn.linear_model import LinearRegression
import matplotlib.pyplot as plt
import os
import glob
import time

OUTPUT_DIR = "allProcessedFrom_virtual_setup"
INPUT_DIR = "virtual_setup/" 

def process_and_plot_signal(file_path, output_dir, log_file):
    """
    Detrends the first column of a CSV file using linear regression,
    calculates raw and detrended variance, saves the trend plot,
    and logs results to a CSV file.
    """
    os.makedirs(output_dir, exist_ok=True)

    # Load and clean data
    df = pd.read_csv(file_path, header=None)
    df = df.apply(pd.to_numeric, errors='coerce')
    y = df.iloc[:, 0].dropna().to_numpy()

    if len(y) == 0:
        print(f"Skipping '{file_path}': no valid data.")
        return

    x = np.arange(len(y)).reshape(-1, 1)

    # Linear regression to find trend
    model = LinearRegression()
    model.fit(x, y)
    trend = model.predict(x)
    detrended = y - trend

    # Compute variances
    raw_var = np.var(y)
    detrended_var = np.var(detrended)

    # Log results
    base_name = os.path.splitext(os.path.basename(file_path))[0]
    result = pd.DataFrame([{
        'file': base_name,
        'raw_variance': raw_var,
        'detrended_variance': detrended_var
    }])

    if not os.path.isfile(log_file):
        result.to_csv(log_file, index=False)
    else:
        result.to_csv(log_file, mode='a', index=False, header=False)

    # Save plot
    plt.figure(figsize=(10, 4))
    plt.plot(y, label='Original Signal')
    plt.plot(trend, label='Fitted Trend', linestyle='--')
    plt.legend()
    plt.title("Linear Detrending")
    plot_path = os.path.join(output_dir, f"{base_name}_trend.png")
    plt.savefig(plot_path, dpi=200)
    plt.close()

# Rename old log file if it exists
if os.path.exists(f"{OUTPUT_DIR}/variance_results.csv"):
    timestamp = time.strftime("%m%d-%H%M%S")
    os.rename(f"{OUTPUT_DIR}/variance_results.csv", f"{OUTPUT_DIR}/variance_results_{timestamp}.csv")

# Process all CSV files in "data/" directory
for csv_file in glob.glob(f"{INPUT_DIR}*.csv"):
    process_and_plot_signal(csv_file, output_dir=OUTPUT_DIR, log_file=f"{OUTPUT_DIR}/variance_results.csv")
