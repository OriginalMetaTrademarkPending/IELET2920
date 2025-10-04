# import numpy as np
# import matplotlib.pyplot as plt
# from scipy import stats
# import statsmodels.api as sm
# import pandas as pd
# from sklearn.linear_model import LinearRegression


# file_name = input("csv file: ")

# # Read the file
# df = pd.read_csv(file_name + '.csv', header=None)

# # Convert all entries to numeric, coerce errors to NaN
# df = df.apply(pd.to_numeric, errors='coerce')

# # Suppose you already loaded your data into a DataFrame called df
# # Example: first column only, dropping NaNs
# y = df[df.columns[0]].dropna().to_numpy()
# x = np.arange(len(y)).reshape(-1, 1)  # Time or index axis

# # Fit linear regression model
# model = LinearRegression()
# model.fit(x, y)

# # Predict the trend
# trend = model.predict(x)

# # Detrend by subtracting the trend from the original signal
# noise = y - trend

# # noise = your noise array

# plt.figure(figsize=(12, 4))

# # 1. Histogram with KDE (approximate)
# plt.subplot(1, 3, 1)
# plt.hist(noise, bins=50, density=True, alpha=0.6, color='g')
# # Plot Gaussian KDE
# xmin, xmax = plt.xlim()
# x_vals = np.linspace(xmin, xmax, 100)
# kde = stats.gaussian_kde(noise)
# plt.plot(x_vals, kde(x_vals), color='black')
# plt.title("Histogram + KDE")

# # 2. Q-Q plot
# plt.subplot(1, 3, 2)
# sm.qqplot(noise, line='s', ax=plt.gca())
# plt.title("Q-Q Plot")

# # 3. Shapiro-Wilk test
# stat, p = stats.shapiro(noise)
# plt.subplot(1, 3, 3)
# plt.text(0.1, 0.5, f"stat = {stat:.3f}   p = {p:.3f}", fontsize=12)
# plt.axis('off')

# plt.tight_layout()
# plt.show()



import numpy as np
import matplotlib.pyplot as plt
from scipy import stats
import statsmodels.api as sm
import pandas as pd
from sklearn.linear_model import LinearRegression

file_name = input("csv file: ")

# Read the file
df = pd.read_csv(file_name + '.csv', header=None)

# Convert all entries to numeric, coerce errors to NaN
df = df.apply(pd.to_numeric, errors='coerce')

y = df[df.columns[0]].dropna().to_numpy()
x = np.arange(len(y)).reshape(-1, 1)

# Fit linear regression model
model = LinearRegression()
model.fit(x, y)

# Predict the trend
trend = model.predict(x)
noise = y - trend

plt.figure(figsize=(8, 4))

# 1. Histogram with KDE
ax1 = plt.subplot(1, 2, 1)
ax1.hist(noise, bins=50, density=True, alpha=0.6, color='g')
xmin, xmax = ax1.get_xlim()
x_vals = np.linspace(xmin, xmax, 100)
kde = stats.gaussian_kde(noise)
ax1.plot(x_vals, kde(x_vals), color='black')
ax1.set_title("Histogram + KDE")

# 2. Q-Q plot
ax2 = plt.subplot(1, 2, 2)
sm.qqplot(noise, line='s', ax=ax2)
ax2.set_title("Q-Q Plot")

# Shapiro-Wilk test
stat, p = stats.shapiro(noise)

# Add stats as text below both plots (using figure-level text)
plt.figtext(0.5, 0.02, f"Shapiro-Wilk test: stat = {stat:.3f}, p = {p:.3f}",
            ha="center", fontsize=12)

plt.tight_layout(rect=[0, 0.05, 1, 1])  # leave space at bottom for text
plt.show()
