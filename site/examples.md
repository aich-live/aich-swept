<script setup>
import Turn from './Turn.vue'
</script>

# Examples

## Swept path through a left turn

Change the vehicle or widen the turn. The shaded area covers the body throughout the manoeuvre.
The dashed line traces the rear axle midpoint. The two outlines show the start and finish.

<Turn />

The slider starts at the vehicle’s estimated minimum rear axle radius.
For a wider turn the calculator adjusts the profile’s kerb radius to model the selected steering lock.
The [guide](./guide.md) explains the assumptions behind each profile.

## Worked examples

<!--@include: ../README.md#worked-->

<!--@include: ../README.md#sources-->
