import pandas as pd
import numpy as np
from sklearn.linear_model import LinearRegression
import matplotlib.pyplot as plt

file_name = input("csv file: ")

# Read the file
df = pd.read_csv(file_name + '.csv', header=None)

# Convert all entries to numeric, coerce errors to NaN
df = df.apply(pd.to_numeric, errors='coerce')

# Suppose you already loaded your data into a DataFrame called df
# Example: first column only, dropping NaNs
y = df[df.columns[0]].dropna().to_numpy()
x = np.arange(len(y)).reshape(-1, 1)  # Time or index axis

# Fit linear regression model
model = LinearRegression()
model.fit(x, y)

# Predict the trend
trend = model.predict(x)

# Detrend by subtracting the trend from the original signal
detrended = y - trend

# Calculate variance of the detrended signal
variance = np.var(detrended)

r_var = np.var(y)

# Print results
print(f"Variance of raw signal: {r_var}")
print(f"Variance of detrended signal: {variance}")

# Optional: plot original vs detrended
plt.figure(figsize=(10, 4))
plt.plot(y, label='Original Signal')
plt.plot(trend, label='Fitted Trend', linestyle='--')
#plt.plot(detrended, label='Detrended Signal')
plt.legend()
plt.title("Detrending a Linearly Decreasing Dataset")

plt.savefig(file_name+'.png',  dpi=200)

plt.show()
