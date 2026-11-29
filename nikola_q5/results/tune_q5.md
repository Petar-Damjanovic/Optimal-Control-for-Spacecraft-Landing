seeds 200-219
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| default | 57.4 | 82% | 89 | 31 | 57 | 75 | -19 | 82 | 49 | 64 | 81 | 66 | hazard 29, off_pad 3, timeout 4 | 5.8 / 17.4 | 86 s |
| gate1 | 59.7 | 84% | 89 | 34 | 57 | 75 | 13 | 82 | 49 | 52 | 81 | 66 | crash 2, hazard 24, off_pad 3, timeout 4 | 5.7 / 16.3 | 89 s |
| zone1.8 | 56.5 | 81% | 89 | 34 | 57 | 75 | -19 | 82 | 49 | 52 | 81 | 66 | crash 1, hazard 30, off_pad 3, timeout 4 | 5.8 / 16.3 | 87 s |
| xtol0.5 | 63.8 | 85% | 89 | 86 | 74 | 79 | -3 | 75 | 53 | 59 | 82 | 43 | crash 3, hazard 19, off_pad 2, out 2, timeout 4 | 5.3 / 15.3 | 87 s |
| gate1+xtol0.5 | 60.0 | 83% | 89 | 69 | 74 | 79 | -9 | 75 | 53 | 44 | 82 | 43 | crash 2, hazard 24, off_pad 2, out 2, timeout 4 | 5.5 / 19.1 | 89 s |
| margin0.1 | 56.2 | 82% | 89 | 40 | 50 | 83 | -34 | 71 | 74 | 64 | 81 | 45 | hazard 33, off_pad 2, out 1, timeout 1 | 5.7 / 17.4 | 83 s |
| margin0.3 | 57.3 | 82% | 89 | 39 | 57 | 79 | -5 | 77 | 63 | 66 | 81 | 27 | crash 2, hazard 27, off_pad 4, out 1, timeout 3 | 5.6 / 16.6 | 91 s |
| term3 | 57.9 | 82% | 89 | 31 | 57 | 75 | -19 | 82 | 55 | 64 | 81 | 66 | hazard 29, off_pad 3, timeout 3 | 5.8 / 17.4 | 86 s |

seeds 200-219
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 63.8 | 85% | 89 | 86 | 74 | 79 | -3 | 75 | 53 | 59 | 82 | 43 | crash 3, hazard 19, off_pad 2, out 2, timeout 4 | 5.0 / 15.3 | 84 s |
| wind | 64.8 | 88% | 89 | 86 | 59 | 80 | -12 | 81 | 79 | 57 | 74 | 56 | crash 1, hazard 23, timeout 1 | 5.1 / 14.3 | 71 s |
| cone75 | 64.6 | 88% | 87 | 82 | 70 | 80 | 26 | 75 | 33 | 76 | 78 | 39 | crash 3, hazard 11, out 2, timeout 8 | 4.5 / 10.8 | 85 s |
| wind+cone75 | 70.8 | 93% | 87 | 81 | 70 | 72 | 26 | 80 | 78 | 81 | 72 | 60 | crash 1, hazard 10, off_pad 2, out 1 | 4.6 / 17.4 | 69 s |
| theta18 | 64.1 | 86% | 89 | 84 | 81 | 83 | 4 | 80 | 28 | 71 | 86 | 34 | crash 4, hazard 15, off_pad 2, out 1, timeout 7 | 4.8 / 14.9 | 97 s |
| wind+theta20 | 64.0 | 87% | 89 | 85 | 73 | 79 | -33 | 81 | 84 | 56 | 82 | 44 | crash 1, hard 1, hazard 23, off_pad 1 | 4.9 / 20.3 | 67 s |

seeds 220-279 (60 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | -18.1 | 33% | nan | nan | nan | nan | -18 | nan | nan | nan | nan | nan | crash 2, hazard 38 | 7.0 / 18.9 | 23 s |
| lat | 42.1 | 75% | nan | nan | nan | nan | 42 | nan | nan | nan | nan | nan | crash 2, hazard 13 | 6.7 / 19.0 | 26 s |
| xmax1 | -18.1 | 33% | nan | nan | nan | nan | -18 | nan | nan | nan | nan | nan | crash 2, hazard 38 | 8.5 / 21.1 | 27 s |
| lat+xmax1 | 42.1 | 75% | nan | nan | nan | nan | 42 | nan | nan | nan | nan | nan | crash 2, hazard 13 | 7.6 / 23.2 | 30 s |

seeds 220-279 (60 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lat+xmax1 | 57.6 | 88% | nan | nan | nan | nan | 58 | nan | nan | nan | nan | nan | hazard 7 | 11.1 / 24.2 | 77 s |

seeds 200-219 (20 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 70.7 | 93% | 87 | 81 | 70 | 72 | 26 | 80 | 78 | 81 | 72 | 60 | crash 1, hazard 10, off_pad 2, out 1 | 6.0 / 23.0 | 88 s |
| lat | 72.5 | 94% | 87 | 81 | 70 | 71 | 40 | 81 | 78 | 81 | 78 | 57 | crash 1, hazard 9, off_pad 1 | 5.1 / 14.2 | 75 s |
| lat+xmax1 | 73.2 | 95% | 87 | 81 | 70 | 71 | 47 | 81 | 78 | 81 | 78 | 57 | crash 1, hazard 8, off_pad 1 | 6.6 / 25.5 | 89 s |

seeds 200-219 (20 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| default | 73.2 | 95% | 87 | 81 | 70 | 71 | 47 | 81 | 78 | 81 | 78 | 57 | crash 1, hazard 8, off_pad 1 | 4.3 / 11.1 | 67 s |
| {"guidance": "gcs"} | 74.7 | 96% | 87 | 81 | 70 | 77 | 45 | 83 | 71 | 81 | 78 | 75 | hazard 7, timeout 1 | 3.0 / 7.0 | 53 s |

seeds 220-239 (20 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| default | 70.6 | 93% | 85 | 74 | 76 | 65 | 67 | 78 | 71 | 74 | 67 | 49 | crash 3, hazard 6, off_pad 1, out 2, timeout 2 | 4.5 / 20.9 | 72 s |
| {"guidance": "gcs"} | 71.6 | 94% | 84 | 68 | 76 | 72 | 52 | 82 | 76 | 74 | 71 | 61 | crash 2, hard 1, hazard 7, out 1, timeout 1 | 3.1 / 20.9 | 51 s |

seeds 200-239 (40 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gcs | 71.8 | 94% | 86 | 78 | 73 | 74 | 41 | 82 | 67 | 78 | 71 | 68 | crash 2, hard 1, hazard 17, off_pad 2, out 1, timeout 2 | 2.9 / 20.6 | 95 s |
| gcs+dr.05 | 72.9 | 94% | 85 | 74 | 73 | 66 | 60 | 79 | 77 | 78 | 70 | 66 | crash 6, hazard 10, off_pad 1, out 6, timeout 1 | 3.4 / 20.2 | 114 s |
| gcs+dr.05e | 71.1 | 93% | 86 | 74 | 66 | 60 | 49 | 78 | 82 | 78 | 69 | 69 | crash 7, hard 1, hazard 15, off_pad 3, out 3 | 3.7 / 20.4 | 104 s |
| gcs+dr.1e | 71.7 | 93% | 84 | 74 | 73 | 68 | 52 | 82 | 71 | 78 | 68 | 68 | crash 6, hard 1, hazard 13, off_pad 2, out 3, timeout 3 | 3.2 / 19.3 | 98 s |
| gcs+m.2+dr.05 | 70.9 | 94% | 86 | 74 | 73 | 68 | 39 | 76 | 83 | 78 | 73 | 60 | crash 5, hard 1, hazard 17, off_pad 1, out 2 | 3.1 / 20.5 | 107 s |
| scp+dr.05e | 71.4 | 93% | 86 | 78 | 66 | 68 | 53 | 80 | 75 | 78 | 70 | 61 | crash 4, hard 1, hazard 13, off_pad 2, out 5, timeout 2 | 5.1 / 27.8 | 184 s |

seeds 200-279 (80 per scenario), scenarios S03,S05,S07,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gcs+dr.05 | 63.9 | 88% | nan | nan | 69 | nan | 49 | nan | 73 | nan | nan | 64 | hard 1, hazard 27, out 6, timeout 4 | 4.5 / 33.3 | 109 s |
| gcs+dr.05+cvx.5 | 68.0 | 94% | nan | nan | 75 | nan | 59 | nan | 75 | nan | nan | 63 | crash 3, hazard 11, timeout 4 | 4.0 / 13.7 | 126 s |
| gcs+dr.05+tc.5 | 62.8 | 88% | nan | nan | 67 | nan | 46 | nan | 73 | nan | nan | 65 | hazard 29, out 6, timeout 4 | 4.4 / 33.3 | 110 s |
| gcs+dr.05+cvx.5+tc.5 | 65.9 | 93% | nan | nan | 69 | nan | 57 | nan | 75 | nan | nan | 63 | crash 3, hazard 15, timeout 4 | 3.9 / 14.1 | 127 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scp+cvx.5 | 71.6 | 96% | 82 | 71 | 67 | 76 | 63 | 67 | 74 | 77 | 76 | 62 | crash 7, hazard 14, out 6, timeout 4 | 5.6 / 23.1 | 412 s |
| gcs+cvx.5 | 72.7 | 96% | 82 | 73 | 75 | 76 | 64 | 73 | 69 | 77 | 78 | 61 | crash 4, hazard 10, out 7, timeout 7 | 3.6 / 22.2 | 328 s |
| scp+dr.05+cvx.5 | 71.9 | 96% | 82 | 73 | 69 | 76 | 56 | 76 | 69 | 76 | 76 | 66 | crash 5, hazard 14, out 4, timeout 7 | 5.3 / 27.7 | 409 s |
| gcs+dr.05+cvx.5 | 72.0 | 97% | 80 | 71 | 75 | 74 | 59 | 68 | 75 | 77 | 78 | 63 | crash 8, hazard 13, out 1, timeout 4 | 3.6 / 25.6 | 285 s |
| gcs+dr.05+cvx.3 | 65.5 | 94% | 75 | 67 | 58 | 74 | 41 | 73 | 71 | 68 | 70 | 56 | crash 18, hazard 19, off_pad 1, out 3, timeout 5 | 3.6 / 14.7 | 314 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gcs+m0+cvx.5 | 72.2 | 96% | 81 | 71 | 71 | 73 | 64 | 77 | 69 | 74 | 78 | 65 | crash 5, hazard 13, out 2, timeout 8 | 3.3 / 17.0 | 255 s |
| gcs+dr.05e.0025+cvx.5 | 72.3 | 97% | 76 | 72 | 71 | 75 | 63 | 70 | 77 | 77 | 78 | 63 | crash 5, hazard 13, out 3, timeout 3 | 3.2 / 19.1 | 252 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F+cvx.5t1 | 73.9 | 96% | 84 | 76 | 74 | 71 | 60 | 78 | 80 | 76 | 74 | 67 | crash 6, hard 1, hazard 16, off_pad 1, out 9, timeout 2 | 3.8 / 22.8 | 245 s |
| F+cvx.5t1.5 | 75.1 | 97% | 82 | 77 | 79 | 78 | 60 | 77 | 77 | 77 | 79 | 66 | crash 6, hazard 9, out 3, timeout 3 | 3.6 / 15.1 | 266 s |
| F+cvx.4t1 | 71.7 | 94% | 83 | 74 | 73 | 69 | 56 | 78 | 77 | 71 | 69 | 67 | crash 8, hazard 20, out 14, timeout 3 | 4.2 / 28.1 | 300 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F+tvx.5 | 72.8 | 97% | 75 | 76 | 77 | 77 | 63 | 76 | 76 | 76 | 74 | 58 | crash 11, hazard 10, out 3, timeout 3 | 4.3 / 21.9 | 333 s |
| F+xa.4 | 74.8 | 97% | 82 | 77 | 79 | 78 | 57 | 77 | 77 | 77 | 79 | 66 | crash 8, hazard 8, out 2, timeout 3 | 4.4 / 22.4 | 309 s |
| F+xa.6 | 74.2 | 97% | 82 | 74 | 79 | 78 | 61 | 77 | 77 | 70 | 79 | 66 | crash 8, hazard 9, out 2, timeout 3 | 3.9 / 17.1 | 293 s |
| F+tvx.5+xa.4 | 72.8 | 97% | 75 | 76 | 77 | 77 | 62 | 76 | 76 | 76 | 74 | 58 | crash 13, hazard 8, out 2, timeout 3 | 4.2 / 25.3 | 312 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| G | 77.0 | 96% | 87 | 70 | 79 | 80 | 59 | 82 | 79 | 80 | 82 | 73 | crash 1, hard 1, hazard 19, off_pad 3, out 2, timeout 2 | 2.8 / 17.1 | 179 s |
| G-proj | 78.1 | 98% | 86 | 78 | 79 | 79 | 65 | 81 | 79 | 79 | 81 | 74 | crash 2, hazard 11, off_pad 2, out 2, timeout 2 | 2.9 / 16.2 | 190 s |
| G+xa.4 | 75.7 | 96% | 87 | 70 | 79 | 80 | 45 | 82 | 79 | 80 | 82 | 73 | crash 1, hard 1, hazard 25, off_pad 3, out 2, timeout 2 | 2.8 / 16.7 | 177 s |
| G+tvx.5 | 76.2 | 98% | 78 | 77 | 80 | 79 | 63 | 80 | 76 | 78 | 79 | 71 | crash 6, hazard 5, off_pad 1, out 2, timeout 4 | 3.7 / 18.0 | 245 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| H+tgt | 77.2 | 97% | 86 | 75 | 81 | 79 | 58 | 81 | 79 | 79 | 81 | 73 | crash 2, hazard 16, off_pad 2, out 2, timeout 2 | 2.9 / 16.1 | 187 s |
| H+tvx.5 | 75.0 | 97% | 76 | 77 | 81 | 78 | 63 | 79 | 76 | 76 | 79 | 66 | crash 10, hazard 6, off_pad 1, out 2, timeout 4 | 3.7 / 19.4 | 266 s |
| H+tgt+tvx.5 | 74.3 | 97% | 75 | 76 | 79 | 77 | 60 | 79 | 76 | 77 | 79 | 65 | crash 12, hazard 7, off_pad 1, out 3, timeout 4 | 3.8 / 15.8 | 269 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| H+vx3 | 77.4 | 97% | 87 | 81 | 77 | 77 | 69 | 80 | 81 | 75 | 82 | 65 | crash 6, hard 1, hazard 14, off_pad 3, timeout 2 | 2.4 / 13.5 | 156 s |
| H+vx4 | 78.0 | 98% | 86 | 76 | 79 | 81 | 63 | 82 | 81 | 77 | 83 | 71 | crash 4, hard 1, hazard 13, out 1, timeout 1 | 2.7 / 13.7 | 194 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| final | 78.0 | 98% | 86 | 79 | 79 | 80 | 61 | 82 | 82 | 79 | 81 | 71 | crash 2, hazard 13, off_pad 1, out 3, timeout 1 | 2.9 / 16.1 | 194 s |
| LG | 76.2 | 96% | 86 | 80 | 79 | 80 | 44 | 82 | 82 | 78 | 81 | 71 | crash 5, hazard 26, off_pad 1, out 3, timeout 1 | 3.0 / 19.7 | 189 s |
| LG+tz1 | 75.1 | 95% | 85 | 78 | 79 | 78 | 43 | 80 | 81 | 78 | 79 | 70 | crash 5, hard 1, hazard 25, off_pad 1, out 3, timeout 2 | 3.5 / 19.8 | 215 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TK1 | 77.3 | 97% | 86 | 79 | 79 | 80 | 59 | 82 | 82 | 76 | 81 | 69 | crash 1, hazard 17, off_pad 1, out 3, timeout 1 | 2.9 / 16.5 | 194 s |
| TK.6 | 77.6 | 97% | 86 | 79 | 79 | 80 | 63 | 82 | 82 | 75 | 81 | 69 | crash 2, hazard 15, off_pad 1, out 3, timeout 1 | 2.9 / 16.5 | 192 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | 76.0 | 95% | 88 | 70 | 80 | 81 | 52 | 77 | 82 | 82 | 84 | 66 | crash 3, hard 3, hazard 26, off_pad 1, out 4, timeout 1 | 4.2 / 47.4 | 279 s |
| C+T3 | 72.4 | 92% | 87 | 56 | 76 | 81 | 35 | 78 | 82 | 81 | 83 | 66 | crash 5, hard 6, hazard 45, off_pad 1, out 4, timeout 1 | 4.2 / 54.3 | 275 s |
| C+T3+tm1 | 73.2 | 93% | 87 | 57 | 78 | 82 | 52 | 77 | 80 | 82 | 83 | 54 | crash 2, hard 1, hazard 46, off_pad 2, out 3, timeout 2 | 4.1 / 41.1 | 253 s |
| T3 | 73.1 | 93% | 87 | 66 | 73 | 80 | 46 | 81 | 82 | 66 | 81 | 69 | crash 9, hard 4, hazard 36, off_pad 1, out 3, timeout 1 | 3.3 / 21.0 | 226 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tm1 | 77.3 | 97% | 87 | 75 | 77 | 81 | 61 | 81 | 80 | 81 | 83 | 67 | crash 2, hazard 17, off_pad 1, out 5, timeout 2 | 3.3 / 31.8 | 245 s |
| tm1.05 | 76.9 | 96% | 87 | 71 | 81 | 79 | 58 | 81 | 77 | 79 | 82 | 74 | crash 2, hard 1, hazard 17, off_pad 1, out 3, timeout 4 | 3.2 / 18.9 | 230 s |
| vg1.6 | 77.5 | 97% | 86 | 74 | 81 | 78 | 63 | 80 | 82 | 80 | 81 | 72 | crash 3, hard 1, hazard 13, off_pad 3, out 2, timeout 1 | 3.1 / 24.9 | 214 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CH-room1.5 | 76.2 | 96% | 87 | 77 | 76 | 77 | 50 | 82 | 82 | 76 | 82 | 74 | crash 7, hazard 24, off_pad 1, out 1, timeout 1 | 3.0 / 19.3 | 170 s |
| CF | 74.1 | 94% | 87 | 75 | 80 | 78 | 41 | 76 | 82 | 76 | 82 | 64 | crash 8, hazard 32, out 3, timeout 1 | 3.4 / 23.8 | 237 s |
| CF-3s | 76.0 | 96% | 86 | 76 | 79 | 79 | 52 | 77 | 82 | 78 | 82 | 68 | crash 5, hazard 21, off_pad 1, out 2, timeout 1 | 3.1 / 23.4 | 216 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| KF | 77.9 | 97% | 86 | 73 | 81 | 79 | 67 | 82 | 82 | 78 | 79 | 72 | crash 4, hazard 13, off_pad 3, out 1, timeout 1 | 2.9 / 17.7 | 196 s |
| KF-hover | 77.9 | 97% | 86 | 73 | 81 | 79 | 67 | 82 | 82 | 78 | 79 | 72 | crash 4, hazard 13, off_pad 3, out 1, timeout 1 | 2.8 / 17.6 | 193 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| SF-term | 77.6 | 97% | 85 | 81 | 84 | 79 | 53 | 82 | 81 | 79 | 80 | 72 | crash 4, hard 1, hazard 4, off_pad 3, out 9, timeout 2 | 3.7 / 15.3 | 236 s |
| SF-all | 57.2 | 82% | 50 | 54 | 59 | 47 | 49 | 61 | 76 | 73 | 41 | 62 | crash 53, hard 2, hazard 8, off_pad 15, out 63, timeout 4 | 9.8 / 33.4 | 668 s |

seeds 200-279 (80 per scenario), scenarios all
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| switch | 80.2 | 99% | 86 | 79 | 79 | 80 | 73 | 82 | 87 | 84 | 81 | 71 | hazard 5, out 3 | 3.6 / 19.3 | 206 s |
| TD-first | 61.1 | 79% | 74 | 54 | 59 | 69 | 68 | 69 | 84 | 28 | 57 | 49 | crash 143, hazard 6, off_pad 15, out 3 | 3.5 / 17.4 | 204 s |
| TD-both | 78.5 | 97% | 81 | 79 | 79 | 80 | 73 | 81 | 87 | 76 | 80 | 69 | hazard 5, off_pad 17, out 3 | 3.5 / 17.7 | 203 s |

seeds 200-279 (80 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| {"term_mpc": true} | 80.7 | 99% | 86 | 79 | 85 | 80 | nan | 82 | nan | nan | 81 | 73 | hazard 1, out 3 | 3.9 / 22.5 | 171 s |

seeds 200-279 (80 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| guard1 | 81.3 | 99% | 88 | 79 | 85 | 82 | nan | 82 | nan | nan | 81 | 74 | hazard 1, out 2 | 5.1 / 22.3 | 227 s |
| guard2 | 81.6 | 100% | 88 | 80 | 85 | 82 | nan | 82 | nan | nan | 81 | 75 | hazard 1, out 1 | 4.6 / 25.2 | 193 s |

seeds 200-279 (80 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| guard2.5 | 81.5 | 99% | 88 | 80 | 85 | 82 | nan | 82 | nan | nan | 81 | 75 | hard 1, hazard 1, out 1 | 4.4 / 35.5 | 154 s |
| guard3 | 81.8 | 100% | 88 | 80 | 85 | 82 | nan | 82 | nan | nan | 81 | 77 | hazard 1 | 4.3 / 11.6 | 161 s |
| guard4 | 81.7 | 100% | 88 | 80 | 85 | 82 | nan | 82 | nan | nan | 81 | 76 | hazard 1 | 4.5 / 12.0 | 166 s |

seeds 200-279 (80 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| v5 | 73.1 | 100% | nan | nan | nan | nan | 73 | nan | nan | nan | nan | nan | - | 6.9 / 7.7 | 41 s |
| S05-ours | 74.0 | 99% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | hazard 1 | 6.0 / 9.5 | 35 s |
| S05-ours-gp | 74.0 | 99% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | hazard 1 | 7.2 / 11.9 | 41 s |
| S05-good-ad | 73.8 | 100% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | - | 7.2 / 12.2 | 43 s |
| S05-good-rs | 72.8 | 100% | nan | nan | nan | nan | 73 | nan | nan | nan | nan | nan | - | 7.5 / 9.3 | 46 s |

seeds 200-279 (80 per scenario), scenarios S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F-coast | 77.6 | 97% | nan | nan | nan | nan | nan | nan | nan | nan | 84 | 71 | crash 1, hard 2, out 2 | 6.0 / 31.1 | 75 s |
| F-coast-t12 | 75.7 | 96% | nan | nan | nan | nan | nan | nan | nan | nan | 84 | 68 | hazard 1, out 6 | 5.9 / 28.4 | 79 s |
| F-coasthi | 79.6 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 83 | 76 | - | 4.3 / 10.6 | 50 s |
| F-vtd16 | 74.7 | 95% | nan | nan | nan | nan | nan | nan | nan | nan | 79 | 70 | crash 3, hard 5 | 4.1 / 9.8 | 46 s |
| F-tgo10 | 80.3 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 83 | 78 | - | 4.1 / 15.3 | 45 s |
| F-vg16 | 77.7 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | 81 | 75 | out 1 | 4.1 / 24.8 | 47 s |

seeds 200-279 (80 per scenario), scenarios S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F-coast-t10 | 76.1 | 96% | nan | nan | nan | nan | nan | nan | nan | nan | 83 | 69 | hard 1, hazard 4, out 2 | 5.4 / 46.4 | 57 s |
| F-coasthi-t10 | 79.5 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | 84 | 75 | hazard 1 | 4.3 / 20.2 | 48 s |
| F-t10-tb3 | 79.6 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 82 | 77 | - | 4.0 / 15.4 | 44 s |
| F-t10-d95 | 79.7 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | 83 | 77 | hard 1 | 3.9 / 12.3 | 42 s |

seeds 400-599 (200 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S05-base | 73.5 | 100% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | - | 7.6 / 11.9 | 104 s |
| S05-good-ad | 74.2 | 100% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | - | 7.2 / 10.3 | 97 s |
| S05-good-ad05 | 74.7 | 100% | nan | nan | nan | nan | 75 | nan | nan | nan | nan | nan | - | 6.8 / 7.8 | 88 s |
| S05-ours | 68.4 | 94% | nan | nan | nan | nan | 68 | nan | nan | nan | nan | nan | crash 1, hazard 10 | 6.5 / 25.1 | 79 s |
| S05-ours-gp | 69.5 | 95% | nan | nan | nan | nan | 70 | nan | nan | nan | nan | nan | hazard 10 | 6.2 / 17.0 | 77 s |
| S05-ours-xm05 | 70.0 | 96% | nan | nan | nan | nan | 70 | nan | nan | nan | nan | nan | crash 1, hazard 7 | 6.2 / 25.2 | 77 s |
| S05-ours-tvx | 74.5 | 100% | nan | nan | nan | nan | 75 | nan | nan | nan | nan | nan | crash 1 | 6.2 / 13.2 | 86 s |

seeds 200-279 (80 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S05-good-ad05 | 74.3 | 100% | nan | nan | nan | nan | 74 | nan | nan | nan | nan | nan | - | 6.7 / 7.7 | 40 s |
| S05-good-ad0 | 74.6 | 100% | nan | nan | nan | nan | 75 | nan | nan | nan | nan | nan | - | 6.9 / 7.9 | 40 s |
| S05-ours-tvx | 75.3 | 100% | nan | nan | nan | nan | 75 | nan | nan | nan | nan | nan | - | 6.0 / 8.8 | 38 s |
| S05-ours-tvx05 | 71.6 | 99% | nan | nan | nan | nan | 72 | nan | nan | nan | nan | nan | hazard 1 | 6.4 / 9.4 | 43 s |

seeds 400-599 (200 per scenario), scenarios S05
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S05-good-ad0 | 75.0 | 100% | nan | nan | nan | nan | 75 | nan | nan | nan | nan | nan | - | 6.8 / 8.6 | 89 s |
| S05-ours-tvx05 | 72.3 | 98% | nan | nan | nan | nan | 72 | nan | nan | nan | nan | nan | crash 3 | 6.3 / 13.2 | 93 s |

seeds 400-599 (200 per scenario), scenarios S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| v6-base | 77.6 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 79 | 76 | hard 1 | 4.1 / 12.3 | 102 s |
| F-tgo10 | 79.3 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 82 | 76 | out 2 | 4.1 / 29.1 | 104 s |

seeds 400-599 (200 per scenario), scenarios S09
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F-coast | 84.2 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 84 | nan | - | 3.9 / 9.1 | 39 s |
| F-coasthi | 83.4 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | 83 | nan | - | 3.9 / 11.1 | 40 s |

seeds 200-279 (80 per scenario), scenarios S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S10-re40 | 77.6 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 78 | - | 4.2 / 9.4 | 27 s |
| S10-re15 | 75.6 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 76 | out 1 | 5.0 / 27.1 | 29 s |
| S10-t105 | 74.7 | 98% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 75 | hard 2 | 4.4 / 11.4 | 28 s |
| S10-capt1 | 73.7 | 96% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 74 | hard 2, out 1 | 4.4 / 11.3 | 28 s |
| S10-cap08 | 75.3 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 75 | out 1 | 4.4 / 24.1 | 28 s |

seeds 400-599 (200 per scenario), scenarios S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S10-re40 | 75.6 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 76 | hazard 1, out 1 | 4.4 / 25.8 | 60 s |
| S10-re15 | 75.9 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 76 | out 1 | 4.9 / 25.4 | 65 s |
| S10-t105 | 76.3 | 100% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 76 | out 1 | 4.3 / 13.4 | 57 s |
| S10-capt1 | 74.9 | 98% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 75 | crash 1, hazard 1, out 1 | 4.4 / 12.4 | 59 s |
| S10-cap08 | 75.1 | 99% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 75 | hazard 2 | 4.2 / 12.0 | 57 s |

seeds 200-279 (80 per scenario), scenarios S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S10-smooth | 66.9 | 94% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 67 | crash 2, hazard 1, out 2 | 5.1 / 24.7 | 38 s |
| S10-smooth20 | 66.7 | 94% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 67 | crash 1, hazard 3, out 1 | 5.3 / 33.0 | 38 s |

seeds 400-599 (200 per scenario), scenarios S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S10-smooth | 65.6 | 93% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 66 | crash 2, hazard 5, out 7 | 5.5 / 24.2 | 80 s |
| S10-smooth20 | 65.0 | 93% | nan | nan | nan | nan | nan | nan | nan | nan | nan | 65 | crash 2, hazard 8, out 4 | 5.8 / 29.2 | 84 s |

seeds 600-799 (200 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| v7-base | 81.8 | 100% | 87 | 81 | 84 | 82 | nan | 81 | nan | nan | 83 | 75 | crash 2, hard 2, hazard 3 | 3.4 / 12.4 | 316 s |
| re15 | 81.7 | 100% | 87 | 81 | 83 | 82 | nan | 80 | nan | nan | 82 | 76 | crash 1, hard 6 | 3.8 / 15.2 | 359 s |
| re40 | 81.8 | 99% | 84 | 81 | 84 | 82 | nan | 82 | nan | nan | 82 | 77 | crash 6, hard 3, hazard 2 | 3.4 / 11.6 | 301 s |
| drift03 | 81.6 | 99% | 87 | 80 | 84 | 81 | nan | 81 | nan | nan | 83 | 75 | crash 2, hard 2, hazard 4 | 3.5 / 11.9 | 324 s |
| drift05 | 81.9 | 100% | 87 | 80 | 84 | 82 | nan | 81 | nan | nan | 84 | 75 | crash 2, hazard 3 | 3.5 / 12.7 | 327 s |
| wind10 | 81.7 | 99% | 87 | 81 | 84 | 81 | nan | 81 | nan | nan | 83 | 74 | crash 2, hard 2, hazard 2, out 2 | 3.5 / 23.6 | 336 s |

seeds 600-799 (200 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| vtd08 | 81.3 | 100% | 87 | 80 | 84 | 81 | nan | 81 | nan | nan | 83 | 74 | crash 1, hard 2, hazard 3 | 3.5 / 12.6 | 326 s |
| vtd09 | 81.7 | 100% | 87 | 80 | 84 | 81 | nan | 81 | nan | nan | 83 | 74 | crash 1, hard 2, hazard 3 | 3.5 / 12.8 | 321 s |

seeds 800-999 (200 per scenario), scenarios S01,S02,S03,S04,S06,S09,S10
| variant | score | success | S01 | S02 | S03 | S04 | S05 | S06 | S07 | S08 | S09 | S10 | failures | ms/step mean / worst | wall |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| v7-base | 81.6 | 99% | 87 | 81 | 84 | 82 | nan | 81 | nan | nan | 82 | 75 | crash 3, hard 5, hazard 2, out 1 | 3.6 / 11.3 | 325 s |
| drift05 | 81.8 | 99% | 87 | 81 | 84 | 82 | nan | 81 | nan | nan | 83 | 75 | crash 3, hard 3, hazard 1, out 1 | 3.5 / 11.8 | 318 s |
| re40 | 80.9 | 98% | 84 | 81 | 83 | 82 | nan | 82 | nan | nan | 81 | 74 | crash 7, hard 7, hazard 5, out 3 | 3.5 / 20.5 | 307 s |

