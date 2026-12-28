package bg.uni.sofia.fmi.simulator.domain;

import bg.uni.sofia.fmi.simulator.domain.enums.PerimeterType;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.stream.Stream;

// Периметърът, който трябва да се патрулира, разделен на клетки, в които могат да се появяват атаки
public class Perimeter { 
    private final int size; // дължина на периметъра, разделен на клетки
    private final PerimeterType type; // типа на перимтъра (линеен, кръг)
    private final List<Attack>[] cells; // масив от списъци, където всяка клетка съдържа атаките, които се намират в нея

    public Perimeter(int size, PerimeterType type) {
        this.size = size;
        this.type = type;
        this.cells = new ArrayList[size];

        for (int i = 0; i < size; i++) {
            cells[i] = new ArrayList<>();
        }
    }

    // Добавяне на атака към периметъра, като се поставя в съответната клетка според позицията й
    public void addAttack(Attack attack) {
        int index = (int) attack.getPosition().getX();

        index = type == PerimeterType.CIRCULAR ? Math.floorMod(index, size) : clamp(index);

        cells[index].add(attack);
    }

    // Получаване на всички атаки в радиус от дадена позиция
    public List<Attack> getNearbyAttacks(double x, double range) {
        List<Attack> result = new ArrayList<>();

        int center = (int) x;
        int r = (int) Math.ceil(range);

        if (type == PerimeterType.CIRCULAR) {
            if (r < 0) { return result; }

            int normalizedCenter = Math.floorMod(center, size);
            if (r >= size / 2) {//Обхвата е по-голям от периметъра, връща всички
                for (List<Attack> cell : cells) {
                    result.addAll(cell);
                }
                return result;
            }

            //Връща всички от normalizedCenter-offset до normalizedCenter+r
            //Math.floorMod е за отрицателните числа, защото връща остатък от деление, който е в интервала [0, size)
            //Ако size=100,normalizedCenter=2,range=5, за 2-4=98
            for (int offset = -r; offset <= r; offset++) {
                result.addAll(cells[Math.floorMod(normalizedCenter + offset, size)]);
            }
            return result;
        }

        int min = clamp(center - r);
        int max = clamp(center + r);
        //Връща всички от center-offset до center+r
        for (int i = min; i <= max; i++) {
            result.addAll(cells[i]);
        }

        return result;
    }

    // Получаване на всички атаки от изминалия път на робота
    public List<Attack> getAttacksObservedAlong(double startX, double endX, double distance,
                                                int direction, double range) {
        if (type == PerimeterType.LINEAR) {
            double min = Math.min(startX, endX) - range;
            double max = Math.max(startX, endX) + range;
            return filterLinearAttacks(getLinearAttacksInInterval(min, max),
                    Math.max(0, min), Math.min(size, max));
        }

        if (distance + 2 * range >= size) {
            return getAllAttacks();
        }
        double lowerStart = direction < 0 ? startX - distance - range : startX - range;
        double arcLength = distance + 2 * range;
        double normalizedStart = normalize(lowerStart);
        return filterCircularAttacks(getCircularAttacksInInterval(lowerStart, arcLength),
                normalizedStart, arcLength);
    }

    private List<Attack> filterLinearAttacks(List<Attack> candidates, double start, double end) {
        List<Attack> result = new ArrayList<>();
        for (Attack attack : candidates) {
            double x = attack.getPosition().getX();
            if (x >= start && x <= end) {
                result.add(attack);
            }
        }
        return result;
    }

    private List<Attack> filterCircularAttacks(List<Attack> candidates, double start, double length) {
        List<Attack> result = new ArrayList<>();
        double tolerance = 4 * Math.ulp(Math.max(size, length));
        for (Attack attack : candidates) {
            double offset = normalize(attack.getPosition().getX()) - start;
            if (offset < 0) {
                offset += size;
            }
            if (offset <= length + tolerance) {
                result.add(attack);
            }
        }
        return result;
    }

    private List<Attack> getLinearAttacksInInterval(double start, double end) {
        List<Attack> result = new ArrayList<>();
        if (end < 0 || start > size) {
            return result;
        }

        int first = cellIndex(Math.max(0, start));
        int last = cellIndex(Math.min(size, end));
        for (int i = first; i <= last; i++) {
            result.addAll(cells[i]);
        }
        return result;
    }

    private List<Attack> getCircularAttacksInInterval(double start, double length) {
        BitSet observedCells = new BitSet(size);
        double normalizedStart = normalize(start);
        double end = normalizedStart + length;
        if (end < size) {
            markCellRange(observedCells, normalizedStart, end);
        } else {
            markCellRange(observedCells, normalizedStart, size);
            markCellRange(observedCells, 0, end - size);
        }

        List<Attack> result = new ArrayList<>();
        for (int cell = observedCells.nextSetBit(0); cell >= 0; cell = observedCells.nextSetBit(cell + 1)) {
            result.addAll(cells[cell]);
        }
        return result;
    }

    private void markCellRange(BitSet observedCells, double start, double end) {
        int first = cellIndex(start);
        int last = cellIndex(end);
        observedCells.set(first, last + 1);
    }

    private int cellIndex(double coordinate) {
        return Math.max(0, Math.min(size - 1, (int) Math.floor(coordinate)));
    }

    private double normalize(double coordinate) {
        double normalized = coordinate % size;
        return normalized < 0 ? normalized + size : normalized;
    }

    private List<Attack> getAllAttacks() {
        List<Attack> result = new ArrayList<>();
        for (List<Attack> cell : cells) {
            result.addAll(cell);
        }
        return result;
    }
    
    // Получаване на всички атаки в периметъра (използва се от Калкулатора на метрики)
    public Stream<Attack> streamAttacks() {
        return Arrays.stream(cells)
                    .flatMap(List::stream);
    }

    // Помощен метод за ограничаване на индекса в рамките на размера на периметъра
    private int clamp(int index) {
        if (index < 0)
            return 0;
        if (index >= size)
            return size - 1;
        return index;
    }

    public int getSize() {
        return size;
    }
    public PerimeterType getType() { return type; }
}
