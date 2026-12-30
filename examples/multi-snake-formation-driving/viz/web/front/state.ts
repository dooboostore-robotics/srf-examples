import type { Robot, Status } from './types.ts';

/** What a robot is doing, for t(...) of the panel and tr(...) of the map: the text and what goes into it */
export const stateOf = (robot: Robot, status: Status): [text: string, ...values: (string | number)[]] => {
  const number = robot.number ?? 0, charger = status.chargers.find(({ robot: taken }) => taken === robot.name)?.name ?? '';
  if (!robot.map) return ['multi-snake-formation-driving.state.map'];
  if (!robot.home) return ['multi-snake-formation-driving.state.no_pose'];
  switch (robot.state) {
    case 'going': return ['multi-snake-formation-driving.state.going'];
    case 'formation': if (!robot.automatic) return [robot.place ? 'multi-snake-formation-driving.state.going' : 'multi-snake-formation-driving.state.there'];
      return number === 1 ? ['multi-snake-formation-driving.state.leader'] : ['multi-snake-formation-driving.state.follows', number - 1];
    case 'returning': return ['multi-snake-formation-driving.state.returning'];
    case 'charging': return ['multi-snake-formation-driving.state.charging', charger];
    case 'charged': return ['multi-snake-formation-driving.state.charged', charger];
    case 'homing': return ['multi-snake-formation-driving.state.homing'];
    default: return robot.detail ? [robot.detail] : number && status.running ? ['multi-snake-formation-driving.state.has_a_number', number] : ['multi-snake-formation-driving.state.waiting'];
  }
};
