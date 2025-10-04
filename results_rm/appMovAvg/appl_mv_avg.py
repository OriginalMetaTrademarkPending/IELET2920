import csv
import sys
from collections import deque

def moving_average(data, window_size):
    result = []
    window = deque(maxlen=window_size)
    for value in data:
        window.append(value)
        result.append(round(sum(window) / len(window), 4))
    return result

def process_csv(input_file, output_file, window_size=5):
    with open(input_file, 'r') as f:
        reader = csv.reader(f)
        header = next(reader)
        
        # Read values from the first column only
        values = []
        for row in reader:
            try:
                values.append(float(row[0]))
            except (ValueError, IndexError):
                continue  # Skip empty or malformed lines

    # Apply moving average
    smoothed = moving_average(values, window_size)

    # Write output CSV
    with open(output_file, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for val in smoothed:
            writer.writerow([val])

if __name__ == '__main__':
    # Example usage:
    fname = 'data_29_130900_unf_rsc-touched'
    input_csv = f'{fname}.csv'
    output_csv = f'{fname}_avgfiltered3.csv'
    window = 3  # Change the window size as needed

    process_csv(input_csv, output_csv, window)
    print(f"Filtered data written to {output_csv}")
