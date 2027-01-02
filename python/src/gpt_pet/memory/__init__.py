"""The pet's knowledge-graph memory (gptpet-plans: Knowledge Graph Memory 01_01_2027), behind
`[memory] enabled`.

- `session`: a run recorded as a session folder (the trace, plus steps.jsonl and memory.jsonl), the
  source of truth the graph is rebuilt from;
- `ontology`: the fixed ontology (Room, Object, Passageway, Person and their relations) and the
  check every extraction goes through;
- `extract`: the vision-model extraction and the background worker that never holds up a tick;
- `resolve`: which graph node a sighting belongs to, and the rows to write;
- `graph`: Neo4j through its HTTP Query API;
- `view`: what the portal's Memory view reads;
- `cli`: `gpt-pet memory import|extract|sync|stats|forget`.
"""
