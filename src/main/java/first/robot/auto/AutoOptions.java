package first.robot.auto;

import first.robot.sim.SimGamePieces;
import first.robot.sim.SimGamePieces.PieceType;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

/**
 * Logged dashboard choices for the custom scoring plan and the simulated starting pieces. Nodes and
 * staged pieces count from the cable bump side on either alliance.
 */
final class AutoOptions {
  private static final int NONE = 0;

  private final LoggedNetworkChooser<Integer> startNode = nodeChooser("Auto Start Node", 8);
  private final LoggedNetworkChooser<Integer> piece = pieceChooser("Auto Pickup", 4, false);
  private final LoggedNetworkChooser<Integer> scoreNode = nodeChooser("Auto Score Node", 7);
  private final LoggedNetworkChooser<Integer> fallback1 =
      pieceChooser("Auto Fallback 1", NONE, true);
  private final LoggedNetworkChooser<Integer> fallback2 =
      pieceChooser("Auto Fallback 2", NONE, true);

  private final LoggedNetworkChooser<PieceType> preloadType =
      typeChooser("Auto Preload Type", SimGamePieces.DEFAULT_PRELOAD);
  private final List<LoggedNetworkChooser<PieceType>> stagedTypes =
      IntStream.rangeClosed(1, ChargedUpField.STAGED_PIECE_COUNT)
          .mapToObj(
              piece ->
                  typeChooser(
                      "Auto Piece " + piece + " Type", SimGamePieces.DEFAULT_STAGED.get(piece - 1)))
          .toList();

  void resetSimPieces(SimGamePieces pieces) {
    var selected = new ArrayList<PieceType>();
    for (var chooser : stagedTypes) {
      selected.add(chooser.get());
    }
    pieces.reset(preloadType.get(), selected);
  }

  private static LoggedNetworkChooser<PieceType> typeChooser(String key, PieceType defaultType) {
    var chooser = new LoggedNetworkChooser<PieceType>(key);
    if (defaultType == PieceType.CUBE) {
      chooser.addDefault("Cube", PieceType.CUBE);
      chooser.add("Cone", PieceType.CONE);
    } else {
      chooser.addDefault("Cone", PieceType.CONE);
      chooser.add("Cube", PieceType.CUBE);
    }
    return chooser;
  }

  /** The plan from the current choices. */
  ScoringPlan plan() {
    var fallbacks = new ArrayList<Integer>();
    for (var chooser : new LoggedNetworkChooser<?>[] {fallback1, fallback2}) {
      Object choice = chooser.get();
      if (choice instanceof Integer value && value != NONE) {
        fallbacks.add(value);
      }
    }
    return new ScoringPlan(
        orDefault(startNode.get(), 8),
        orDefault(piece.get(), 4),
        orDefault(scoreNode.get(), 7),
        fallbacks);
  }

  private static int orDefault(Integer value, int fallback) {
    return value == null ? fallback : value;
  }

  private static LoggedNetworkChooser<Integer> nodeChooser(String key, int defaultNode) {
    var chooser = new LoggedNetworkChooser<Integer>(key);
    for (int node = 1; node <= ChargedUpField.NODE_COUNT; node++) {
      String label = nodeLabel(node);
      if (node == defaultNode) {
        chooser.addDefault(label, node);
      } else {
        chooser.add(label, node);
      }
    }
    return chooser;
  }

  private static LoggedNetworkChooser<Integer> pieceChooser(
      String key, int defaultPiece, boolean allowNone) {
    var chooser = new LoggedNetworkChooser<Integer>(key);
    if (allowNone) {
      if (defaultPiece == NONE) {
        chooser.addDefault("None", NONE);
      } else {
        chooser.add("None", NONE);
      }
    }
    for (int piece = 1; piece <= ChargedUpField.STAGED_PIECE_COUNT; piece++) {
      String label = pieceLabel(piece);
      if (piece == defaultPiece) {
        chooser.addDefault(label, piece);
      } else {
        chooser.add(label, piece);
      }
    }
    return chooser;
  }

  static String nodeLabel(int node) {
    String side =
        node == 1 ? ", bump side" : node == ChargedUpField.NODE_COUNT ? ", loading zone side" : "";
    return "Node " + node + " (" + (ChargedUpField.isCubeNode(node) ? "cube" : "cone") + side + ")";
  }

  static String pieceLabel(int piece) {
    String side =
        piece == 1
            ? " (bump side)"
            : piece == ChargedUpField.STAGED_PIECE_COUNT ? " (loading zone side)" : "";
    return "Piece " + piece + side;
  }
}
