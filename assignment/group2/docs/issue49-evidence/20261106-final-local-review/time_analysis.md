# Route estimate vs observed time

| run | estimate s | moving s | stopped s | parking phase s | mission s | estimate - moving | % |
| --- | --- | --- | --- | --- | --- | --- | --- |
| main11-formal-d01-p1 | 210.03 | 225.73 | 16.96 | 16.05 | 246.69 | -15.7 | -7.0% |
| main11-formal-d01-p2 | 210.03 | 225.13 | 16.06 | 16.0 | 275.19 | -15.1 | -6.7% |
| main11-formal-d02-p1 | 208.31 | 224.05 | 14.84 | 16.25 | 242.89 | -15.74 | -7.0% |
| main11-formal-d02-p2 | 208.31 | 223.59 | 13.2 | 16.15 | 270.79 | -15.28 | -6.8% |
| main11-formal-d03-p1 | 177.96 | 193.71 | 4.67 | 16.14 | 202.38 | -15.75 | -8.1% |
| main11-formal-d03-p2 | 177.96 | 192.9 | 4.4 | 16.17 | 231.3 | -14.94 | -7.7% |
| main11-formal-d04-p1 | 86.76 | 94.64 | 5.96 | 16.34 | 104.6 | -7.88 | -8.3% |
| main11-formal-d04-p2 | 86.76 | 93.81 | 4.46 | 16.03 | 132.27 | -7.05 | -7.5% |
| main11-formal-d05-p1 | 146.27 | 159.37 | 9.52 | 16.43 | 172.89 | -13.1 | -8.2% |
| main11-formal-d05-p2 | 146.27 | 157.06 | 9.53 | 16.13 | 200.59 | -10.79 | -6.9% |
| main11-formal-d06-p1 | 211.13 | 224.57 | 16.92 | 15.85 | 245.49 | -13.44 | -6.0% |
| main11-formal-d06-p2 | 211.13 | 223.6 | 16.29 | 16.26 | 273.89 | -12.47 | -5.6% |
| main11-formal-d07-p1 | 87.82 | 95.39 | 3.9 | 16.47 | 103.29 | -7.57 | -7.9% |
| main11-formal-d07-p2 | 87.82 | 93.87 | 3.52 | 16.21 | 131.39 | -6.05 | -6.4% |
| main11-formal-d08-p1 | 238.53 | 255.29 | 28.5 | 16.28 | 287.79 | -16.76 | -6.6% |
| main11-formal-d08-p2 | 238.53 | 254.2 | 27.29 | 16.38 | 315.49 | -15.67 | -6.2% |
| main11-formal-d09-p1 | 177.83 | 192.6 | 21.39 | 16.15 | 217.99 | -14.77 | -7.7% |
| main11-formal-d09-p2 | 177.83 | 191.54 | 20.55 | 16.25 | 246.09 | -13.71 | -7.2% |
| main11-formal-d10-p1 | 205.52 | 227.85 | 13.24 | 16.09 | 245.09 | -22.33 | -9.8% |
| main11-formal-d10-p2 | 205.52 | 223.37 | 13.2 | 16.12 | 270.57 | -17.85 | -8.0% |
| main11-formal-d11-p1 | 148.16 | 159.51 | 16.08 | 16.2 | 179.59 | -11.35 | -7.1% |
| main11-formal-d11-p2 | 148.16 | 158.49 | 15.0 | 16.1 | 207.49 | -10.33 | -6.5% |

Moving time counts only frames above 0.5 m/s, so red lights and
queueing are excluded on both sides of the comparison. A negative
value means the estimate is shorter than the measured moving time;
the residual comes from junction slowdowns and the end-of-route stop.
