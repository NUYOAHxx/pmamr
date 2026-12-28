type Samples = number[][]
type Member = { samples: Samples; fleet_precision_samples?: Samples }

// Both streams use the world clock and [seconds, x, y, yaw, ...]. The sparse
// precision.samples in a single-car report use a different layout and no clock.
export function fleetTrack(member: Member) {
  const nav = member.samples
  const fine = member.fleet_precision_samples ?? []
  const xy = (row: number[]) => [row[1], row[2]]
  const path = nav.map(xy)
  const correction = fine.map(xy)
  if (fine.length && path.length) correction.unshift(path[path.length - 1])
  return { samples: nav.concat(fine), navCount: nav.length, path, correction }
}

export function fleetReplay(members: Member[], selected: number) {
  const tracks = members.map(fleetTrack)
  // Early arrivals stop recording. Keep their final poses through the last peer's hold.
  const times = new Set<number>()
  for (const track of tracks) for (const row of track.samples) times.add(row[0])
  return { tracks, selected, times: Array.from(times).sort((a, b) => a - b) }
}
export type FleetReplay = ReturnType<typeof fleetReplay>

export function fleetFrame(track: ReturnType<typeof fleetTrack>, elapsed: number) {
  let low = 0, high = track.samples.length
  while (low < high) {
    const mid = (low + high) >>> 1
    if (track.samples[mid][0] <= elapsed) low = mid + 1
    else high = mid
  }
  const row = track.samples[low - 1]
  return {
    index: low - 1,
    row,
    fine: low > track.navCount,
    ended: !!row && elapsed > row[0] && low === track.samples.length,
  }
}
