import numpy as np
import cv2
import os

from tensorflow.keras.models import Sequential
from tensorflow.keras.layers import Conv2D, MaxPooling2D, Flatten, Dense, Dropout, BatchNormalization, ReLU

from tensorflow.keras.utils import to_categorical
from sklearn.model_selection import train_test_split

# import random, tensorflow as tf
# random.seed(56); np.random.seed(56); tf.random.set_seed(56)



def load_images(img_path):
    
    images_and_labels = []
    labels_path = os.path.join(img_path, 'labels.txt')

    with open(labels_path, 'r') as file:
        for line in file:
            line = line.rstrip()
            img, classification = line.split(',')
            img = os.path.join(img_path, img + '.png')
            images_and_labels.append([img, int(classification)])

    return images_and_labels


def pre_process_image(image_path, augment=True, crop=True, size_threshold=(64, 64), resize_dim=(128, 128)):
    image = cv2.imread(image_path)

    if image is None:
        return None

    if crop:

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        color_ranges = [
            (np.array([140, 80, 150]), np.array([170, 255, 255])),  # Pink
            (np.array([90, 80, 150]), np.array([130, 255, 255])),   # Blue
            (np.array([35, 80, 150]), np.array([85, 255, 255])),    # Green
            (np.array([0, 80, 150]), np.array([10, 255, 255])),     # Red lower
            (np.array([170, 80, 150]), np.array([180, 255, 255]))   # Red upper
        ]

        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in color_ranges:
            mask |= cv2.inRange(hsv, lower, upper)


        # If no color use gray
        if cv2.countNonZero(mask) == 0:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            gray = cv2.medianBlur(gray, 5)
            _, mask = cv2.threshold(gray, 100, 255, cv2.THRESH_BINARY)

        edges = cv2.Canny(mask, 50, 200)
        edges = cv2.dilate(edges, None, iterations=2)
        edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((5,5), np.uint8))

        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            img_area = image.shape[0] * image.shape[1]
            filtered_contours = [c for c in contours if 500 < cv2.contourArea(c) < img_area * 0.5]

            if filtered_contours:
                target_contour = max(filtered_contours, key=cv2.contourArea)
                x, y, w, h = cv2.boundingRect(target_contour)

                margin = 30
                if w < size_threshold[0] or h < size_threshold[1] or x < margin or y < margin or (x + w) > (image.shape[1] - margin) or (y + h) > (image.shape[0] - margin):
                    cropped = image
                else:
                    cropped = image[y-10:y+h+10, x-10:x+w+10]

                # cv2.imshow('Image', cropped)
                # cv2.waitKey(0)
                # cv2.destroyAllWindows()
                image = cropped

        if augment:
            # Rotate randomly by 15 degrees
            angle = np.random.randint(-15, 15)
            height, width = image.shape[:2]
            rot_matrix = cv2.getRotationMatrix2D((width // 2, height // 2), angle, 1.0)
            image = cv2.warpAffine(image, rot_matrix, (width, height))

            # Random vertical flip
            if np.random.rand() > 0.5:
                image = cv2.flip(image, 0)

            # Adjust brightness
            brightness = np.random.randint(-30, 30)
            image = cv2.convertScaleAbs(image, alpha=1, beta=brightness)
        
    image = cv2.resize(image, resize_dim)

    
    # cv2.imshow('Image', image)
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()

    return image


def prepare_dataset(images_and_labels, augment = True, crop = True, testing = False):
    # process images in the train/test set
    if not testing:
        images, labels = [], []
        for i in range(len(images_and_labels)):
            processed_image = pre_process_image(images_and_labels[i][0], augment=augment, crop=crop)
            if processed_image is not None:
                images.append(processed_image)
                labels.append(images_and_labels[i][1])
        images = np.array(images, dtype=np.float32) / 255.0
        labels = to_categorical(np.array(labels), num_classes=6)
    else:
        images = []
        labels = []
        for i in range(len(images_and_labels)):
            processed_image = pre_process_image(images_and_labels[i][0], augment=False, crop=False)
            if processed_image is not None:
                images.append(processed_image)
                labels.append(images_and_labels[i][1])
        images = np.array(images, dtype=np.float32) / 255.0
        labels = to_categorical(np.array(labels), num_classes=6)

    return images, labels

        

def split_data(data, training_ratio = 0.8):
    # np.random.shuffle(data)
    # # print(data)
    # split = int(len(data) * training_ratio)
    # training_data = data[:split]
    # testing_data = data[split:]

    X = [d[0] for d in data]
    y = [d[1] for d in data]
    X_train, X_test, y_train, y_test = train_test_split(
        X, y, test_size=(1 - training_ratio), stratify=y, random_state=42
    )
    training_data  = list(map(list, zip(X_train, y_train)))
    testing_data   = list(map(list, zip(X_test, y_test)))

    return training_data, testing_data


def train_model(input_shape, num_classes=6):
    model = Sequential([
        Conv2D(16, (3,3), activation='relu', input_shape=input_shape),
        MaxPooling2D((2,2)),
        Dropout(0.1),

        Conv2D(32, (3,3), activation='relu'),
        MaxPooling2D((2,2)),
        Dropout(0.15),

        Conv2D(64, (3,3), activation='relu'),
        MaxPooling2D((2,2)),
        Dropout(0.2),

        Flatten(),
        Dense(128, activation='relu'),
        Dropout(0.25),
        Dense(num_classes, activation='softmax')
    ])

    model.compile(optimizer='adam', loss='categorical_crossentropy', metrics=['accuracy'])
    
    return model


def test_model(data):
    pass

def main():
    img_path = '2025F_imgs/'
    images_and_labels = load_images(img_path)

    training_data, testing_data = split_data(images_and_labels)

    train_images, train_labels = prepare_dataset(training_data, augment=True, crop=False)
    test_images, test_labels = prepare_dataset(testing_data, augment=False, crop=False, testing = True)

    # model = train_model(training_data)
    model = train_model(train_images.shape[1:])
    running = model.fit(train_images, train_labels, epochs=30, batch_size=32, validation_data=(test_images, test_labels))

    train_acc = running.history['accuracy'][-1]
    val_acc = running.history['val_accuracy'][-1]
    print(f"Final Training Accuracy: {train_acc*100:.2f}%")
    print(f"Final Validation Accuracy: {val_acc*100:.2f}%")
    
    model.save('classification_model.keras')
    print("Model saved as classification_model.keras")

if __name__ == "__main__":
    main()
