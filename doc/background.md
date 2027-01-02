# Background

This page holds three figures on the motivation for CBGL and on how it works. The theory, the key aspects and the experimental performance of CBGL are presented in the IROS 2024 article that [Citation](../README.md#citation) in the README gives.

The article ranks poses by the Cumulative Absolute Error per Ray, CAER, which is the default of the setting `metric`. Since version 1.2.0 the node offers a second metric, `truncated_squares`, which the article does not cover. [The metric](parameters.md#metric) describes both.

<p align="center">
  <img src="https://i.imgur.com/kAD8AmS.png?1">
</p>

<p align="center">
  <img src="https://i.imgur.com/LQBwg7G.png">
</p>

<p align="center">
  <img src="https://i.imgur.com/0qt3chL.png">
</p>
