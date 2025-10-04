import pandas as pd
import glob
import os

# Find all CSV files in current folder (excluding ones that already have "_output" in the name)
csv_files = [f for f in glob.glob("*.csv") if "_skimmed" not in f]

for file in csv_files:
    # Read CSV
    df = pd.read_csv(file)

    # Keep every 4th row
    df_thinned = df.iloc[::4]

    # Build output filename
    name, ext = os.path.splitext(file)
    output_file = f"{name}_skimmed{ext}"

    # Save
    df_thinned.to_csv(output_file, index=False)
    print(f"Processed {file} -> {output_file}")
