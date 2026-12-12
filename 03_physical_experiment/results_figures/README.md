# Physical Experiment Results

The two folders contain the result figures for the two experimental
scenarios presented in the paper.

| Folder | Initial configuration | Target configuration |
|---|---|---|
| [scenario1](scenario1/) | Configuration associated with the Up arrow key | Configuration associated with the Down arrow key |
| [scenario2](scenario2/) | Configuration associated with the Left arrow key | Configuration associated with the Right arrow key |

The arrow keys refer to the predefined configurations in the experiment
code, rather than the robots' directions of motion.

Each scenario folder contains four JPG images matching manuscript
Figure 12(a)-(d) for `scenario1` and Figure 13(a)-(d) for `scenario2`.
The filename suffixes identify the panels:

| Suffix | Panel | Quantity |
|---|---|---|
| `curve1_minimum_distance.jpg` | (a) | Minimum inter-agent distance |
| `curve2_maximum_speed.jpg` | (b) | Velocity infinity norm |
| `curve3_iteration_error.jpg` | (c) | Iteration error |
| `curve4_maximum_component.jpg` | (d) | Maximum number of agents in any connected subgraph |

Filenames start with `N6_scenario1_` or `N6_scenario2_`. The reference lines
shown in the manuscript are retained.
