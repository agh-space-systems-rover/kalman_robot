import styles from './gamepad-selector.module.css';

import { GamepadMode, gamepads, setGamepadMode } from '../common/gamepads';
import { faBan, faGamepad, faGear, faOilWell, faProjectDiagram } from '@fortawesome/free-solid-svg-icons';
import { FontAwesomeIcon } from '@fortawesome/react-fontawesome';
import { useCallback, useEffect, useState } from 'react';

import ContextMenu from '../components/context-menu';

const MODES = [
  { mode: GamepadMode.Wheels, name: 'Wheels', icon: faGear },
  { mode: GamepadMode.Arm, name: 'Arm', icon: faProjectDiagram },
  { mode: GamepadMode.Drill, name: 'Drill', icon: faOilWell },
  { mode: GamepadMode.None, name: 'Unassigned', icon: faBan }
];

export default function GamepadSelector() {
  const [_, setRerenderCount] = useState(0);

  const rerender = useCallback(() => {
    setRerenderCount((prev) => prev + 1);
  }, []);

  useEffect(() => {
    window.addEventListener('gamepads-update', rerender);
    return () => window.removeEventListener('gamepads-update', rerender);
  }, [rerender]);

  return (
    <>
      {gamepads.map((pad) => (
        <ContextMenu
          key={pad.id}
          items={MODES.map(({ mode, name, icon }) => ({
            icon,
            text: name,
            onClick: () => setGamepadMode(pad.id, mode)
          }))}
          openOnClick={true}
          className={styles['gamepad-selector']}
          tooltip={`Gamepad ${pad.id}`}
        >
          <FontAwesomeIcon icon={faGamepad} className={styles['gamepad-icon']} />
          <FontAwesomeIcon
            icon={MODES.find(({ mode }) => mode === pad.mode)?.icon ?? faBan}
            className={styles['mode-icon']}
          />
        </ContextMenu>
      ))}
    </>
  );
}
