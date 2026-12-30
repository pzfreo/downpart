partdown 2
assembly "Three clips" {
  use a = part("clip.part")
  use b = part("clip.part")
  use c = part("clip.part")
  joint hold_a = fixed(world, a.seat, same_way: true)
  joint hold_b = fixed(world, b.turned, same_way: true)
  joint hold_c = fixed(world, c.moved, same_way: true)
}
