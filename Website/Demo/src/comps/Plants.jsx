import React, { useState, useId } from "react";
import "./Plants.css";

const walls = [
  [
    ["Basil", "Mint", "Lettuce"],
    ["Parsley", "Basil", "Mint"],
    ["Lettuce", "Mint", "Basil"],
  ],
  [
    ["Mint", "Parsley", "Basil"],
    ["Basil", "Lettuce", "Mint"],
    ["Parsley", "Mint", "Lettuce"],
  ],
  [
    ["Lettuce", "Basil", "Mint"],
    ["Mint", "Parsley", "Basil"],
    ["Basil", "Lettuce", "Parsley"],
  ],
];

const plantStyles = {
  Basil: {
    light: "#a1ecc0",
    middle: "#36a979",
    dark: "#126044",
    width: 17,
    height: 35,
    angles: [-65, 55, -35, 30, 0],
  },
  Mint: {
    light: "#9df5de",
    middle: "#3bbba4",
    dark: "#176657",
    width: 13,
    height: 32,
    angles: [-75, 70, -48, 45, -20, 18],
  },
  Lettuce: {
    light: "#c6f5a2",
    middle: "#75c77d",
    dark: "#28784a",
    width: 22,
    height: 29,
    angles: [-78, 78, -55, 55, -30, 30, 0],
  },
  Parsley: {
    light: "#91e6b4",
    middle: "#34a66d",
    dark: "#15563c",
    width: 12,
    height: 38,
    angles: [-65, 60, -40, 40, -15, 12],
  },
};

function PlantModel({ name }) {
  const id = useId().replace(/:/g, "");
  const style = plantStyles[name] || plantStyles.Basil;

  return (
    <svg
      viewBox="0 0 160 150"
      className="holo-plant"
      aria-hidden="true"
    >
      <defs>
        <linearGradient
          id={`leaf-${id}`}
          x1="0%"
          y1="0%"
          x2="100%"
          y2="100%"
        >
          <stop offset="0%" stopColor={style.light} />
          <stop offset="45%" stopColor={style.middle} />
          <stop offset="100%" stopColor={style.dark} />
        </linearGradient>

        <linearGradient id={`pot-${id}`}>
          <stop offset="0%" stopColor="#3d7777" />
          <stop offset="22%" stopColor="#aad5cf" />
          <stop offset="45%" stopColor="#659d99" />
          <stop offset="80%" stopColor="#326768" />
          <stop offset="100%" stopColor="#9adbd3" />
        </linearGradient>

        <linearGradient
          id={`soil-${id}`}
          x1="0%"
          y1="0%"
          x2="0%"
          y2="100%"
        >
          <stop offset="0%" stopColor="#102d29" />
          <stop offset="100%" stopColor="#39564a" />
        </linearGradient>

        <radialGradient id={`light-${id}`}>
          <stop
            offset="0%"
            stopColor="#58efdc"
            stopOpacity="0.35"
          />
          <stop
            offset="100%"
            stopColor="#58efdc"
            stopOpacity="0"
          />
        </radialGradient>
      </defs>

      {/* Ground reflection */}

      <ellipse
        cx="80"
        cy="134"
        rx="58"
        ry="12"
        fill={`url(#light-${id})`}
      />

      <ellipse
        cx="80"
        cy="133"
        rx="35"
        ry="7"
        fill="#061d20"
        opacity="0.6"
      />

      {/* Glass pot */}

      <path
        d="
          M45 85
          L53 123
          Q55 134 80 135
          Q105 134 107 123
          L115 85
          Z
        "
        fill={`url(#pot-${id})`}
        stroke="#b3f4e5"
        strokeWidth="0.8"
        opacity="0.9"
      />

      {/* Pot reflections */}

      <path
        d="M51 91 L59 122 Q62 127 70 128"
        fill="none"
        stroke="#e3fff7"
        strokeWidth="3"
        strokeLinecap="round"
        opacity="0.35"
      />

      <path
        d="M108 92 L101 123"
        fill="none"
        stroke="#b5fff0"
        strokeWidth="1.4"
        opacity="0.3"
      />

      {/* Pot opening */}

      <ellipse
        cx="80"
        cy="85"
        rx="35"
        ry="12"
        fill="#86bcb5"
        stroke="#d1fff5"
        strokeWidth="1"
      />

      <ellipse
        cx="80"
        cy="85"
        rx="31"
        ry="9"
        fill={`url(#soil-${id})`}
      />

      {/* Stems */}

      {style.angles.map((angle, index) => (
        <path
          key={`stem-${index}`}
          d={`
            M80 85
            Q${80 + angle * 0.12} 65
            ${80 + angle * 0.35} 50
          `}
          stroke={style.middle}
          strokeWidth="2.4"
          strokeLinecap="round"
          fill="none"
        />
      ))}

      {/* Leaves */}

      {style.angles.map((angle, index) => {
        const width = style.width;
        const height = style.height;

        const x = 80 + angle * 0.35;
        const y = 50 + Math.abs(angle) * 0.18;

        return (
          <g
            key={index}
            transform={`translate(${x} ${y}) rotate(${angle})`}
          >
            <path
              d={`
                M0 0
                C${-width} -5
                ${-width} ${-height + 8}
                0 ${-height}
                C${width} ${-height + 8}
                ${width} -5
                0 0
              `}
              fill={`url(#leaf-${id})`}
              stroke={style.light}
              strokeWidth="0.65"
              opacity="0.96"
            />

            {/* Leaf depth */}

            <path
              d={`
                M0 0
                C${-width} -5
                ${-width} ${-height + 8}
                0 ${-height}
                Q-4 ${-height / 2} 0 0
              `}
              fill="#ffffff"
              opacity="0.12"
            />

            {/* Main vein */}

            <path
              d={`M0 0 Q-3 ${-height / 2} 0 ${-height + 3}`}
              stroke="#d9fff0"
              strokeWidth="0.8"
              fill="none"
              opacity="0.65"
            />

            {/* Small veins */}

            {[0.3, 0.5, 0.7].map((level) => (
              <g key={level}>
                <path
                  d={`
                    M0 ${-height * level}
                    Q${-width * 0.35} ${-height * level - 2}
                    ${-width * 0.65} ${-height * level - 5}
                  `}
                  stroke="#d9fff0"
                  strokeWidth="0.5"
                  opacity="0.4"
                  fill="none"
                />

                <path
                  d={`
                    M0 ${-height * level}
                    Q${width * 0.35} ${-height * level - 2}
                    ${width * 0.65} ${-height * level - 5}
                  `}
                  stroke="#d9fff0"
                  strokeWidth="0.5"
                  opacity="0.4"
                  fill="none"
                />
              </g>
            ))}
          </g>
        );
      })}
    </svg>
  );
}

export default function Plants() {
  const [currentWall, setCurrentWall] = useState(0);
  const [selectedPlant, setSelectedPlant] = useState(null);

  function changeWall(index) {
    const nextWall = (index + walls.length) % walls.length;

    setCurrentWall(nextWall);
    setSelectedPlant(null);
  }

  return (
    <div className="plants-page">
      <div className="plants-heading">
        <div>
          <h1>Plants & Care</h1>
          <p>Greenhouse monitoring</p>
        </div>

        <div className="plants-count">
          27 Plants
        </div>
      </div>

      {/* Navigation */}

      <div className="wall-navigation">
        <button
          className="wall-arrow"
          onClick={() => changeWall(currentWall - 1)}
          aria-label="Previous wall"
        >
          ‹
        </button>

        <div className="wall-tabs">
          {walls.map((_, index) => (
            <button
              key={index}
              className={
                currentWall === index
                  ? "wall-tab active"
                  : "wall-tab"
              }
              onClick={() => changeWall(index)}
            >
              Wall {index + 1}
            </button>
          ))}
        </div>

        <button
          className="wall-arrow"
          onClick={() => changeWall(currentWall + 1)}
          aria-label="Next wall"
        >
          ›
        </button>
      </div>

      {/* Greenhouse */}

      <div className="greenhouse-view">
        <div className="greenhouse-grid"></div>

        <div className="greenhouse-top">
          <span>GREENHOUSE</span>
          <span>WALL 0{currentWall + 1}</span>
        </div>

        <div className="shelves-container" key={currentWall}>
          {walls[currentWall].map((row, rowIndex) => (
            <div className="plant-shelf" key={rowIndex}>
              <div className="shelf-surface"></div>
              <div className="shelf-front"></div>

              {row.map((plant, colIndex) => {
                const position =
                  String.fromCharCode(65 + rowIndex) +
                  (colIndex + 1);

                const selected =
                  selectedPlant?.position === position;

                return (
                  <button
                    key={position}
                    className={`plant-item ${
                      selected ? "selected" : ""
                    }`}
                    onClick={() =>
                      setSelectedPlant({
                        name: plant,
                        position,
                        row: rowIndex + 1,
                        column: colIndex + 1,
                      })
                    }
                  >
                    <div className="plant-platform"></div>

                    <PlantModel name={plant} />

                    <div className="plant-label">
                      <span>{position}</span>
                      {plant}
                    </div>
                  </button>
                );
              })}
            </div>
          ))}
        </div>
      </div>

      {/* Wall indicators */}

      <div className="wall-indicators">
        {walls.map((_, index) => (
          <button
            key={index}
            aria-label={`Go to wall ${index + 1}`}
            className={currentWall === index ? "active" : ""}
            onClick={() => changeWall(index)}
          />
        ))}
      </div>

      {/* Selected plant */}

      {selectedPlant && (
        <div className="plant-information">
          <div>
            <h3>{selectedPlant.name}</h3>
            <p>
              Wall {currentWall + 1} · Shelf {selectedPlant.row}
              {" "}· Position {selectedPlant.position}
            </p>
          </div>

          <button
            onClick={() => setSelectedPlant(null)}
            aria-label="Close plant information"
          >
            ×
          </button>
        </div>
      )}
    </div>
  );
}