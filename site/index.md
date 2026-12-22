<script setup>
import Drive from './Drive.vue'
</script>

# aich-swept

Plan a low-speed vehicle manoeuvre and measure how close the body comes to each obstacle.

[Examples](./examples.md) · [Guide](./guide.md) · [API](./api.md) · [Validation](./validation.md) ·
[Changelog](./changelog.md)

<Drive />

Change the gate width to see how much room the front corner needs as the vehicle turns in.
The shaded bands span the front and rear wheel centre paths on each side.
The tree trunk counts as an obstacle. The canopy does not.

## Why use it

<!--@include: ../README.md#why-->

## Performance

<!--@include: ../README.md#performance-->

## Install

Run `npm install aich-swept` with Node.js 22 or later. Use ES modules.

## Reverse into a space

<!--@include: ../README.md#quick-->
