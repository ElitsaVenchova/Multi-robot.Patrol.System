package bg.uni.sofia.fmi.simulator.config;

import org.yaml.snakeyaml.Yaml;
import java.beans.Introspector;
import java.beans.PropertyDescriptor;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;

/** Loads scenarios and self-contained experiment snapshots from disk or classpath. */
public class ConfigLoader {
    // Основният клас, който се ползва за зареждане на конфигурации
    public SimulationConfig load(String path) {
        SimulationConfig config = read(path, SimulationConfig.class);
        SchemaValidator.validate(config);
        return config;
    }
    // Отваря файла като YAML от зададения клас
    public static <T> T read(String path, Class<T> type) {
        try (InputStream stream = open(path)) {
            return new Yaml().loadAs(new InputStreamReader(stream, StandardCharsets.UTF_8), type);
        } catch (IOException e) { throw new IllegalArgumentException("Cannot read configuration: " + path, e); }
    }
    // Отваря файла като InputStream
    public static InputStream open(String path) throws IOException {
        if (Files.isRegularFile(Path.of(path))) return Files.newInputStream(Path.of(path));
        InputStream stream = ConfigLoader.class.getClassLoader().getResourceAsStream(path);
        if (stream == null) throw new FileNotFoundException(path);
        return stream;
    }
    /** Plain YAML without Java object tags. */
    public static String toYaml(Object value) { return new Yaml().dump(tree(value)); }
    // Копира конфигурацията
    public static SimulationConfig copy(SimulationConfig value) {
        return new Yaml().loadAs(toYaml(value), SimulationConfig.class);
    }

    /** Apply sparse section overrides before binding the effective scenario.
     *  Използва се при експериментите. */
    public static SimulationConfig withOverrides(SimulationConfig base, Map<String, ?> overrides) {
        Map<String, Object> effective = beanTree(base);
        for (var entry : overrides.entrySet()) {
            String section = entry.getKey();
            Object value = entry.getValue();
            if (value == null) continue;
            if (value instanceof Map<?, ?> fields && effective.get(section) instanceof Map<?, ?> inherited) {
                Map<Object, Object> merged = new LinkedHashMap<>();
                boolean changesModel = inherited.containsKey("model") && fields.containsKey("model")
                        && !Objects.equals(inherited.get("model"), fields.get("model"));
                if (!changesModel) merged.putAll(inherited);
                merged.putAll(fields);
                effective.put(section, merged);
            } else {
                effective.put(section, value);
            }
        }
        return new Yaml().loadAs(toYaml(effective), SimulationConfig.class);
    }

    // Превръща обект в YAML-обект (Map, List, Enum) като първо се опитва да разбере типа му
    private static Object tree(Object value) {
        if (value == null || value instanceof String || value instanceof Number || value instanceof Boolean) return value;
        if (value instanceof Enum<?>) return ((Enum<?>) value).name();
        if (value instanceof Map<?, ?>) {
            Map<String, Object> result = new TreeMap<>();
            ((Map<?, ?>) value).forEach((k, v) -> result.put(k.toString(), tree(v)));
            return result;
        }
        if (value instanceof Iterable<?>) {
            List<Object> result = new ArrayList<>();
            for (Object item : (Iterable<?>) value) result.add(tree(item));
            return result;
        }
        return beanTree(value);
    }

    private static Map<String, Object> beanTree(Object value) {
        try {
            Map<String, Object> result = new TreeMap<>();
            for (PropertyDescriptor property : Introspector.getBeanInfo(value.getClass(), Object.class).getPropertyDescriptors()) {
                if (property.getReadMethod() != null && property.getWriteMethod() != null)
                    result.put(property.getName(), tree(property.getReadMethod().invoke(value)));
            }
            return result;
        } catch (Exception e) { throw new IllegalArgumentException("Cannot serialize configuration", e); }
    }
}
