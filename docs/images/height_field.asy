settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;

pen ink = Black;
pen blueInk = RoyalBlue;
pen gridEdgePen = ink + 1.05px;
pen diagPen = blueInk + 0.65px + opacity(0.65);
pen baseGridPen = DimGray + 0.65px + linetype(new real[] {4.0, 2.8});
pen dropPen = DimGray + 0.75px + linetype(new real[] {3.5, 2.5});
pen xAxisPen = FireBrick + 1.85px;
pen yAxisPen = SeaGreen + 1.85px;
pen zAxisPen = blueInk + 1.85px;
pen dimPen = ink + 0.95px;
pen extPen = DimGray + 0.65px;
pen heightPen = SeaGreen + 1.65px;
pen text = fontsize(11pt);
pen smallText = fontsize(10pt);
pen idxText = fontsize(9.5pt);

real arrowSize = 6.5px;
real dimArrow = 5.0px;

currentprojection = orthographic((3.5, 4.3, 4.6), up = Y);
triple lightDirection = unit((2.0, 3.2, 2.6));

pen ShadeTri(triple a, triple b, triple c, real alpha = 1.0)
{
  triple n = unit(cross(b - a, c - a));
  real k = 0.72 + 0.28 * max(0.0, dot(n, lightDirection));
  return k * AliceBlue + opacity(alpha);
}

picture pic;
unitsize(pic, 82px);

// 4 x 4 sample grid (countX = 4 columns along +x, countZ = 4 rows along +z)
int countX = 4;
int countZ = 4;
real sx = 1.0;
real sz = 1.0;

// Smooth rolling heights[row][col]:
// Origin (0,0) sits at y = 0 so (0, 0, 0) and all three axes read unobstructed.
real[][] h = {
  { 0.00, 0.24, 0.42, 0.26 },
  { 0.22, 0.66, 0.94, 0.58 },
  { 0.28, 0.72, 1.04, 0.98 },
  { 0.20, 0.46, 0.60, 0.40 },
};

triple P(int col, int row)
{
  return (col * sx, h[row][col], row * sz);
}

triple B(int col, int row)
{
  return (col * sx, 0.0, row * sz);
}

// Base reference grid on the y = 0 (xz) plane
for (int col = 0; col < countX; ++col)
  draw(pic, B(col, 0) -- B(col, countZ - 1), baseGridPen);
for (int row = 0; row < countZ; ++row)
  draw(pic, B(0, row) -- B(countX - 1, row), baseGridPen);

// Vertical drop lines on the outer corners
draw(pic, B(countX - 1, 0) -- P(countX - 1, 0), dropPen);
draw(pic, B(0, countZ - 1) -- P(0, countZ - 1), dropPen);
draw(pic, B(countX - 1, countZ - 1) -- P(countX - 1, countZ - 1), dropPen);

// Coordinate axes from origin (0, 0, 0)
real xMax = (countX - 1) * sx;
real zMax = (countZ - 1) * sz;

// Subtle segments of x and z axes beneath the terrain
draw(pic, (0, 0, 0) -- (xMax, 0, 0), xAxisPen + opacity(0.50));
draw(pic, (0, 0, 0) -- (0, 0, zMax), zAxisPen + opacity(0.50));

// Draw the 3 x 3 height field cells in back-to-front painter's order.
// Box3D fixed triangulation per cell (row, col):
//   triangle 0 = (11, 21, 12) = (col,row), (col,row+1), (col+1,row)
//   triangle 1 = (22, 12, 21) = (col+1,row+1), (col+1,row), (col,row+1)
for (int row = 0; row < countZ - 1; ++row)
{
  for (int col = 0; col < countX - 1; ++col)
  {
    triple v11 = P(col, row);
    triple v12 = P(col + 1, row);
    triple v21 = P(col, row + 1);
    triple v22 = P(col + 1, row + 1);

    path3 t0 = v11 -- v21 -- v12 -- cycle;
    path3 t1 = v22 -- v12 -- v21 -- cycle;

    draw(pic, surface(t0, planar = true), ShadeTri(v11, v21, v12, 0.94), nolight);
    draw(pic, surface(t1, planar = true), ShadeTri(v22, v12, v21, 0.94), nolight);

    // Fixed cell diagonal (21 -- 12)
    draw(pic, v21 -- v12, diagPen);

    // Quad cell edges
    draw(pic, v11 -- v12 -- v22 -- v21 -- cycle, gridEdgePen);
  }
}

// Sample vertex dots
for (int row = 0; row < countZ; ++row)
  for (int col = 0; col < countX; ++col)
    dot(pic, P(col, row), ink + 3.0px);

// Axes extending cleanly past the terrain bounds
draw(pic, (xMax, 0, 0) -- (xMax + 1.35, 0, 0), xAxisPen, Arrow3(arrowSize));
draw(pic, (0, 0, zMax) -- (0, 0, zMax + 1.15), zAxisPen, Arrow3(arrowSize));
draw(pic, (0, 0, 0) -- (0, 1.85, 0), yAxisPen, Arrow3(arrowSize));
dot(pic, (0, 0, 0), ink + 4.2px);

label(pic, "$(0, 0, 0)$", (0, 0, 0) + (-0.16, 0.14, 0.0), W, ink + smallText);
label(pic, "$x$ (columns, \texttt{countX})", (xMax + 1.38, 0, 0), E, FireBrick + text);
label(pic, "$y$ (height)", (0, 1.90, 0), N, SeaGreen + text);
label(pic, "$z$ (rows, \texttt{countZ})", (0, 0, zMax + 1.18), SW, blueInk + text);

// Row 0 sample indices (0, 1, 2, 3) along +x and column 0 indices (4, 8, 12) along +z
label(pic, "0", P(0, 0) + (0.12, 0.14, -0.06), NE, ink + idxText);
for (int col = 1; col < countX; ++col)
  label(pic, string(col), P(col, 0) + (0.04, 0.14, -0.08), N, ink + idxText);

for (int row = 1; row < countZ; ++row)
  label(pic, string(row * countX), P(0, row) + (-0.16, 0.08, 0.06), W, ink + idxText);

// Height sample callout on the front-right tall sample (col = 3, row = 2)
int hCol = 3;
int hRow = 2;
triple hBot = B(hCol, hRow);
triple hTop = P(hCol, hRow);
draw(pic, hBot -- hTop, heightPen, Arrows3(dimArrow));
dot(pic, hBot, SeaGreen + 3.4px);
dot(pic, hTop, SeaGreen + 4.0px);
label(pic, "$y = \texttt{scale.y} \cdot h$", 0.5 * (hBot + hTop) + (0.14, -0.04, 0.02), E, SeaGreen + smallText);

// Cell spacing dimension helper
void DrawDim(triple a, triple b, triple offset, string txt, pair align)
{
  triple d = unit(offset);
  real gap = 0.06;
  real over = 0.08;
  draw(pic, (a + gap * d) -- (a + offset + over * d), extPen);
  draw(pic, (b + gap * d) -- (b + offset + over * d), extPen);
  draw(pic, (a + offset) -- (b + offset), dimPen, Arrows3(dimArrow));
  label(pic, txt, 0.5 * (a + b) + offset, align, ink + smallText);
}

// scale.x along front-left cell edge (z = 3, x from 1 to 2)
DrawDim(B(1, 3), B(2, 3), (0, 0, 0.45), "\texttt{scale.x}", SW);

// scale.z along front-right cell edge (x = 3, z from 2 to 3)
DrawDim(B(3, 2), B(3, 3), (0.45, 0, 0), "\texttt{scale.z}", SE);

frame f = pic.fit();
pair lo = min(f);
pair hi = max(f);
add(shift(-lo.x, -lo.y) * f);
label("\texttt{heights[row * countX + col]}", (0.5 * (hi.x - lo.x), -14px), S, ink + smallText);
