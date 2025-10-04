import pandas as pd

# Read the CSV
df = pd.read_csv("data_25_191742_S_skimmed.csv")

# Replace NaN values with the string "FUCK"
df = df.fillna("FUCK")

# Save back to CSV
df.to_csv("output.csv", index=False)
print("NaN values replaced and saved to output.csv")
