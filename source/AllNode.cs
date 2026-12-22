// Copyright (C) 2022 Maxim Gumin, The MIT License (MIT)

using System;
using System.Linq;
using System.Xml.Linq;
using System.Collections.Generic;

class AllNode : RuleNode
{
    override protected bool Load(XElement xelem, bool[] parentSymmetry, Grid grid)
    {
        if (!base.Load(xelem, parentSymmetry, grid)) return false;
        matches = new List<(int, int, int, int)>();
        matchMask = AH.Array2D(rules.Length, grid.state.Length, false);
        return true;
    }

    override public void Reset()
    {
        base.Reset();
        if (matchCount != 0)
        {
            matchMask.Set2D(false);
            matchCount = 0;
        }
    }

    void Fit(int r, int x, int y, int z, bool[] newstate, int MX, int MY)
    {
        Rule rule = rules[r];
        for (int dz = 0; dz < rule.OMZ; dz++) for (int dy = 0; dy < rule.OMY; dy++) for (int dx = 0; dx < rule.OMX; dx++)
                {
                    byte value = rule.output[dx + dy * rule.OMX + dz * rule.OMX * rule.OMY];
                    if (value != 0xff && newstate[x + dx + (y + dy) * MX + (z + dz) * MX * MY]) return;
                }
        last[r] = true;
        for (int dz = 0; dz < rule.OMZ; dz++) for (int dy = 0; dy < rule.OMY; dy++) for (int dx = 0; dx < rule.OMX; dx++)
                {
                    byte newvalue = rule.output[dx + dy * rule.OMX + dz * rule.OMX * rule.OMY];
                    if (newvalue != 0xff)
                    {
                        int sx = x + dx, sy = y + dy, sz = z + dz;
                        int i = sx + sy * MX + sz * MX * MY;
                        newstate[i] = true;
                        grid.state[i] = newvalue;
                        ip.changes.Add((sx, sy, sz));
                    }
                }
    }

    override public bool Go()
    {
        if (!base.Go()) return false;
        lastMatchedTurn = ip.counter;

        if (trajectory != null)
        {
            if (counter >= trajectory.Length) return false;
            Array.Copy(trajectory[counter], grid.state, grid.state.Length);
            counter++;
            return true;
        }

        if (matchCount == 0) return false;

        int MX = grid.MX, MY = grid.MY;
        int waiting = 0; //matches that are unreachable now, but may become reachable when the fields change
        if (potentials != null)
        {
            double firstHeuristic = 0;
            bool firstHeuristicComputed = false;

            List<((int r, int x, int y, int z) match, double key)> list = new();
            for (int m = 0; m < matchCount; m++)
            {
                var (r, x, y, z) = matches[m];
                if (!grid.Matches(rules[r], x, y, z)) //a waiting match may be outdated
                {
                    matchMask[r][x + y * MX + z * MX * MY] = false;
                    continue;
                }
                double? heuristic = Field.DeltaPointwise(grid.state, rules[r], x, y, z, fields, potentials, grid.MX, grid.MY);
                if (heuristic != null)
                {
                    double h = (double)heuristic;
                    if (!firstHeuristicComputed)
                    {
                        firstHeuristic = h;
                        firstHeuristicComputed = true;
                    }
                    double u = ip.random.NextDouble();
                    list.Add((matches[m], temperature > 0 ? Math.Pow(u, Math.Exp((h - firstHeuristic) / temperature)) : -h + 0.001 * u));
                }
                else matches[waiting++] = (r, x, y, z);
            }
            if (list.Count == 0)
            {
                matchCount = waiting;
                return false;
            }

            var ordered = list.OrderBy(pair => -pair.key).ToArray();
            for (int k = 0; k < ordered.Length; k++)
            {
                var (r, x, y, z) = ordered[k].match;
                matchMask[r][x + y * MX + z * MX * MY] = false;
                Fit(r, x, y, z, grid.mask, MX, MY);
            }
        }
        else
        {
            int[] shuffle = new int[matchCount];
            shuffle.Shuffle(ip.random);
            for (int k = 0; k < shuffle.Length; k++)
            {
                var (r, x, y, z) = matches[shuffle[k]];
                matchMask[r][x + y * MX + z * MX * MY] = false;
                Fit(r, x, y, z, grid.mask, MX, MY);
            }
        }

        for (int n = ip.first[lastMatchedTurn]; n < ip.changes.Count; n++)
        {
            var (x, y, z) = ip.changes[n];
            grid.mask[x + y * MX + z * MX * MY] = false;
        }
        counter++;
        matchCount = waiting;
        return true;
    }
}
