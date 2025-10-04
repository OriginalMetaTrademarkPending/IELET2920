import pandas as pd

file_name = input("file:")

df = pd.read_csv(file_name, header=None)  # header=None avoids treating the first row as column names

df = df.apply(pd.to_numeric, errors='coerce')

print(df.var(ddof=1))

input("Enter...")