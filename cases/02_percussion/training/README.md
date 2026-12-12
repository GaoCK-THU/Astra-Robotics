# Replaying or training the underlying stroke policy

This stage prepares the base 21 groups and 51 strikes. The concert solver in the parent directory adds the hi-hat subdivisions and other contact controls before generating the final 59 strikes. Running this stage alone does not produce the final film.

## CPU replay

From this directory, install PyTorch in the Python environment used for the solver and run the following command. The saved policy was checked with PyTorch 2.6.0 on CPU. On Linux the rollout compiler needs g++ and OpenMP. On macOS it uses clang++.

```sh
python3 replay.py
```

The replay checks the policy's predicted actions, runs three 28-second articulated trajectories and compares the final tip positions and contact times with the supplied controls. All model inputs use numeric NumPy archives.

| File | Purpose |
| --- | --- |
| `piece.npz` | Base joint references and strike targets |
| `player.xml` | Articulated robot, sticks, mallet and simplified training contacts |
| `policy.npz` | Encoder, actor and critic parameters |
| `ppo.npz` | Actions before local refinement |
| `concert.npz` | Refined actions, base hit measurements and 14,000 control samples |

## Regenerating the reference and retraining

Use a working copy because these commands replace the supplied inputs. Run them from this directory. `policy.py` solves the initial normal strokes using cross-entropy search. The reference generator then maps them to spatial poses, and `prepare.py` computes joint targets. The browser renderer is independent of this training generator.

```sh
python3 policy.py
ESBUILD="${ESBUILD:-../../../node_modules/.bin/esbuild}"
"$ESBUILD" target.js --bundle --platform=node --outfile=reference.cjs
node reference.cjs
python3 prepare.py
```

To train a new actor and critic, use CUDA-enabled PyTorch on Linux. The policy and value network run on the GPU. The MuJoCo rollouts run on the CPU. The seed is 620. Training is stochastic and exact outcomes may depend on the runtime. The last two commands can run independently using the supplied policy and PPO actions.

```sh
python3 train.py
python3 polish.py
python3 replay.py
```

`polish.py` refines the actions for this score. Rebuild the full performance with `cd .. && sh run.sh all`. New policies or reference inputs can change the timing and invalidate release-specific regression checks.
