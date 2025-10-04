import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

file_name = input("csv file: ")

# Read the file
df = pd.read_csv(file_name + '.csv', header=None)

# Convert all entries to numeric, coerce errors to NaN
df = df.apply(pd.to_numeric, errors='coerce')

# Suppose you already loaded your data into a DataFrame called df
# Example: first column only, dropping NaNs
y0= df[df.columns[0]].dropna().to_numpy()
y1= df[df.columns[1]].dropna().to_numpy()
y2= df[df.columns[2]].dropna().to_numpy()

x = np.arange(len(y0)).reshape(-1, 1)  # Time or index axis


# Optional: plot original vs detrended
plt.figure(figsize=(10, 4))
plt.plot(y0, label='ma')
plt.plot(y1, label='mf')
plt.plot(y2, label='sig')

plt.legend()
plt.title("Gripping test")

plt.savefig(file_name+'-all.png',  dpi=200)

plt.show()
