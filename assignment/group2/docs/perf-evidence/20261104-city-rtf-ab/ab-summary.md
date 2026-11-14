# City RTF A/B

## A-protocol-contended

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 3 | 3 | 0.4821 | 1.0000 | 0.5137 | 0.4780 | 0.5811 | 0.4780 | 0.5811 |
| OPT | 3 | 3 | 0.5108 | 1.0596 | 0.5323 | 0.5048 | 0.5813 | 0.5048 | 0.5813 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ab-1-base | BASE | 0.5811 | 60.24 | 103.67 | 377.330 | 1.000 | 0 | 855 |
| ab-3-base | BASE | 0.4780 | 60.24 | 126.01 | 377.329 | 1.000 | 0 | 750 |
| ab-5-base | BASE | 0.4821 | 60.24 | 124.96 | 377.330 | 1.000 | 0 | 750 |
| ab-2-opt | OPT | 0.5813 | 60.24 | 103.63 | 377.326 | 1.000 | 0 | 915 |
| ab-4-opt | OPT | 0.5048 | 60.24 | 119.33 | 377.326 | 1.000 | 0 | 840 |
| ab-6-opt | OPT | 0.5108 | 60.24 | 117.92 | 377.326 | 1.000 | 0 | 810 |

## ablation-contended

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P1 | 2 | 2 | 0.4638 | n/a | 0.4939 | 0.4638 | 0.5241 | 0.4638 | 0.5241 |
| P2 | 2 | 2 | 0.5045 | n/a | 0.5210 | 0.5045 | 0.5375 | 0.5045 | 0.5375 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| abl-1-p1 | P1 | 0.5241 | 60.24 | 114.94 | 377.326 | 1.000 | 0 | 795 |
| abl-3-p1 | P1 | 0.4638 | 60.24 | 129.89 | 377.330 | 1.000 | 0 | 765 |
| abl-2-p2 | P2 | 0.5045 | 60.24 | 119.40 | 377.326 | 1.000 | 0 | 810 |
| abl-4-p2 | P2 | 0.5375 | 60.24 | 112.07 | 377.326 | 1.000 | 0 | 885 |

## ablation-quiet

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P1 | 2 | 2 | 0.6097 | n/a | 0.6118 | 0.6097 | 0.6140 | 0.6097 | 0.6140 |
| P2 | 2 | 2 | 0.8430 | n/a | 0.8435 | 0.8430 | 0.8439 | 0.8430 | 0.8439 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ablq-1-p1 | P1 | 0.6097 | 60.24 | 98.81 | 377.329 | 1.000 | 0 | 870 |
| ablq-3-p1 | P1 | 0.6140 | 60.24 | 98.11 | 377.326 | 1.000 | 0 | 870 |
| ablq-2-p2 | P2 | 0.8430 | 60.24 | 71.46 | 377.331 | 1.000 | 0 | 1080 |
| ablq-4-p2 | P2 | 0.8439 | 60.24 | 71.38 | 377.329 | 1.000 | 0 | 1065 |

## B-protocol-quiet

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 3 | 3 | 0.5930 | 1.0000 | 0.5957 | 0.5924 | 0.6018 | 0.5924 | 0.6018 |
| OPT | 3 | 3 | 0.8798 | 1.4835 | 0.8803 | 0.8736 | 0.8876 | 0.8736 | 0.8876 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| abq-1-base | BASE | 0.6018 | 60.24 | 100.10 | 377.330 | 1.000 | 0 | 855 |
| abq-3-base | BASE | 0.5930 | 60.24 | 101.58 | 377.326 | 1.000 | 0 | 840 |
| abq-5-base | BASE | 0.5924 | 60.24 | 101.69 | 377.329 | 1.000 | 0 | 840 |
| abq-2-opt | OPT | 0.8876 | 60.24 | 67.86 | 377.330 | 1.000 | 0 | 1080 |
| abq-4-opt | OPT | 0.8736 | 60.24 | 68.95 | 377.332 | 1.000 | 0 | 1080 |
| abq-6-opt | OPT | 0.8798 | 60.24 | 68.47 | 377.329 | 1.000 | 0 | 1080 |

## fp16-reference

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| OPT_AMP | 3 | 3 | 0.8875 | n/a | 0.8861 | 0.8816 | 0.8891 | 0.8816 | 0.8891 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| amp-opt-1 | OPT_AMP | 0.8816 | 60.24 | 68.33 | 377.326 | 1.000 | 0 | 1042 |
| amp-opt-2 | OPT_AMP | 0.8891 | 60.24 | 67.75 | 377.326 | 1.000 | 0 | 1035 |
| amp-opt-3 | OPT_AMP | 0.8875 | 60.24 | 67.88 | 377.326 | 1.000 | 0 | 1035 |

## A-A-control

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 2 | 2 | 0.5896 | 1.0000 | 0.5941 | 0.5896 | 0.5987 | 0.5896 | 0.5987 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cbase-1 | BASE | 0.5896 | 60.24 | 102.17 | 377.326 | 1.000 | 0 | 825 |
| cbase-2 | BASE | 0.5987 | 60.24 | 100.62 | 377.329 | 1.000 | 0 | 862 |

## integrity-gate

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 1 | 1 | 0.6006 | 1.0000 | 0.6006 | 0.6006 | 0.6006 | 0.6006 | 0.6006 |
| OPT | 1 | 1 | 0.5515 | 0.9183 | 0.5515 | 0.5515 | 0.5515 | 0.5515 | 0.5515 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| gate-base-01 | BASE | 0.6006 | 20.24 | 33.70 | 263.427 | 1.000 | 0 | 930 |
| gate-opt-01 | OPT | 0.5515 | 20.24 | 36.70 | 262.912 | 1.000 | 0 | 900 |

## closed-loop

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 1 | 1 | 0.5063 | 1.0000 | 0.5063 | 0.5063 | 0.5063 | 0.5063 | 0.5063 |
| OPT | 1 | 1 | 0.5219 | 1.0308 | 0.5219 | 0.5219 | 0.5219 | 0.5219 | 0.5219 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| loop-base-01 | BASE | 0.5063 | 110.24 | 217.73 | 377.326 | 1.000 | 0 | 750 |
| loop-opt-01 | OPT | 0.5219 | 110.24 | 211.23 | 377.326 | 1.000 | 0 | 810 |

## fp32-reference

| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| OPT | 2 | 2 | 0.8726 | n/a | 0.8762 | 0.8726 | 0.8798 | 0.8726 | 0.8798 |

| run | arm | interval RTF | sim span s | wall span s | mileage m | moving share | hard stops | GPU MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| quiet-opt-1 | OPT | 0.8726 | 60.24 | 69.03 | 377.329 | 1.000 | 0 | 1080 |
| quiet-opt-2 | OPT | 0.8798 | 60.24 | 68.47 | 377.331 | 1.000 | 0 | 1110 |
