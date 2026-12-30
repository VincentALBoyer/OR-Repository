# Colored Bin Packing Problem

**Vincent Boyer, M. Angélica Salazar-Aguilar.** Branch-and-price for the colored bin packing problem. arXiv:2612.42412.
https://arxiv.org/abs/2612.42412

In the colored bin packing problem, items with a size and a color are packed into the minimum number of bins of a given
capacity, such that the items of every bin can be ordered without two consecutive items of the same color.

This folder holds the instances that we can share, the best solution that we found for each of the 1947 instances of
the paper, and the raw results of the experiments.

## Contents

| Folder | Content |
|---|---|
| `Instances/` | the 477 instances that we generated (sets `U`, `Z` and `ANI`) |
| `Solutions/` | the best solution of all 1947 instances (JSON), one folder per set, and `summary.csv` |
| `Results/` | `results.xlsx`, the raw results of the experiments, one sheet per experiment |

## Instances

### Available here

These three sets follow the descriptions of Borges et al. (2024). We regenerated them, as the original files are not
public, so they are not the same files as in that paper.

| Set | Instances | Description |
|---|---|---|
| `U` | 360 | 300 or 500 items, uniform sizes and colors: `CBU_M<items>_L<capacity>_Q<colors>_<big or small>_<number>` |
| `Z` | 60 | 300 or 500 items, colors that follow a Zipf distribution: `CBZ_M<items>_L<capacity>_<number>` |
| `ANI` | 57 | ANI instances of the BPPLIB (Delorme et al., 2018), colored with two colors from an optimal solution of the uncolored problem: `CBANI_<BPPLIB name>` |

Format (text, one item type per line; items of the same size and color form a type):

```
NAME
CAPACITY COLORS -1 TYPES
SIZE COLOR DEMAND
...
```

Colors are numbered from 0. The `-1` is a placeholder and can be ignored.

### Available from their authors

We cannot redistribute the following instances. Please download them from their source.

| Instances | Link |
|---|---|
| The other 1470 instances of the paper (AI, FalkenauerT, Random10to80 and Random25to50, in several colorings), from da Silva et al. (2024) | [GitLab repository of the authors](https://gitlab.com/renanfernandofranco/fast-neighborhood-search-heuristics-for-the-colorful-bin-packing-problem), folder `instances/` (we used commit `a27b053`) |
| The colored knapsack instances used to compare the pricing algorithms, from Ciccarelli et al. (2026) | [Zenodo, doi 10.5281/zenodo.21865116](https://doi.org/10.5281/zenodo.21865116) |
| The original, uncolored bin packing instances (BPPLIB), from Delorme et al. (2018) | [BPPLIB](https://site.unibo.it/operations-research/en/research/bpplib-a-bin-packing-problem-library) |

Our name of an instance of da Silva et al. is `<folder>_<file name up to .txt>`: `AI-Q2_201_2500_DI_0` is the file
`201_2500_DI_0.txt-Q2` of their folder `instances/AI-Q2`. Sizes and colors are unchanged.

## Solutions

`Solutions/<set>/<instance>.json`:

```
{"instance": name, "capacity": capacity, "n_items": number of items, "lb": best lower bound proved,
 "ub": number of bins, "optimal": true if lb = ub, "n_bins": number of bins,
 "bins": [
  {"load": total size, "n_items": items in the bin, "colours": {color: count, ...}, "items": [[size, color, count], ...]},
  ...
 ]}
```

A bin with N items is feasible if its load is at most the capacity and no color has more than ⌈N/2⌉ items; this is
equivalent to the existence of an order without two consecutive items of the same color. All solutions were checked
against their instance: items, capacity and colors.

`Solutions/summary.csv` gives, for every instance, its set, number of items, capacity, bounds and whether the solution
is proved optimal (1773 of the 1947).

## Results

`Results/results.xlsx` has one sheet per experiment. Its first sheet, `README`, describes every column.

| Sheet | Content |
|---|---|
| `instances` | best bounds over all our runs and best published results, one row per instance |
| `main_runs` | branch-and-price, three runs of 300 s on the 1947 instances |
| `one_hour_runs` | branch-and-price, one hour on the instances left open |
| `compact_models` | our reimplementations of the three compact models of Borges et al. (2024) on 181 instances, 300 s |
| `pricing` | our labeling algorithm against the published code of DP1 and DP2 (Ciccarelli et al., 2026) on pricing problems of our instances |
| `pricing_large_capacity` | our labeling algorithm with and without the rules of DP1 on the pricing problems with a capacity of 10^6 |
| `pricing_benchmark` | our labeling algorithm against DP1 and DP2 on the benchmark of Ciccarelli et al. (2026), totals per file |

The branch-and-price and the compact models ran on an Intel Core i7-11850H (2.5 GHz, 64 GB, Windows 11, frequency boost
disabled) with Gurobi 13.0.1 and one thread per run; the pricing comparisons ran on an Intel Core i7-1165G7 (32 GB).
Results may differ slightly from one run to another, as the heuristics are limited in time.

The published results in the sheet `instances` come from the repository of da Silva et al. (2024), linked above.

## References

- Borges, Y. G. F., Schouery, R. C. S., & Miyazawa, F. K. (2024). Mathematical models and exact algorithms for the
  Colored Bin Packing Problem. *Computers & Operations Research*, 164, 106527. https://doi.org/10.1016/j.cor.2023.106527
- Ciccarelli, F., Helber, A., & Mühmer, E. (2026). The colored knapsack problem: structural properties and exact
  algorithms. *International Transactions in Operational Research*. https://doi.org/10.1111/itor.70302
- da Silva, R. F. F., Borges, Y. G. F., & Schouery, R. C. S. (2024). Fast neighborhood search heuristics for the colored
  bin packing problem. *Annals of Operations Research*, 343(1), 125–152. https://doi.org/10.1007/s10479-024-06323-8
- Delorme, M., Iori, M., & Martello, S. (2018). BPPLIB: a library for bin packing and cutting stock problems.
  *Optimization Letters*, 12(2), 235–250. https://doi.org/10.1007/s11590-017-1192-z
