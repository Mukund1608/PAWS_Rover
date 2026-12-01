from pathlib import Path
MODEL_DIR = Path(__file__).resolve().parents[1]/"audio_models"



import numpy as np
from ai_edge_litert.interpreter import Interpreter


# Modules calculate the probablity of a cat/dog being present in audio
# Emotional state probability is also calculated --> negative vs non-negative



    # ----------------------------------------------------------#
    #                                                           #
    #                                                           #
    #                       General Setup                       #
    #                                                           #
    #                                                           #
    # ----------------------------------------------------------#

# -----------------------------
# YAMNet
# -----------------------------
interpreter_yamnet = Interpreter(model_path=str(MODEL_DIR/"yamnet.tflite"), num_threads=1)
def runner_yamnet(*,waveform):
    index=interpreter_yamnet.get_input_details()[0]['index']
    interpreter_yamnet.resize_tensor_input(index,[len(waveform)],strict=True)
    interpreter_yamnet.allocate_tensors()
    interpreter_yamnet.set_tensor(index,waveform)
    interpreter_yamnet.invoke()
    outputs=interpreter_yamnet.get_output_details()
    embeddings=next(o for o in outputs if len(o['shape'])==2 and o['shape'][-1]==1024)
    return {'embeddings':interpreter_yamnet.get_tensor(embeddings['index'])}

# -----------------------------
# PAWS-species_model
# -----------------------------
interpreter_paws = Interpreter(model_path=str(MODEL_DIR/"paws_audio.tflite"), num_threads=1)
interpreter_paws.allocate_tensors()
paws_input = (interpreter_paws.get_input_details()[0])
paws_output = (interpreter_paws.get_output_details()[0])

# -----------------------------
# PAWS-emotion_model - dog
# -----------------------------
interpreter_dog_emotion = Interpreter(model_path=str(MODEL_DIR/"paws_emotion_dog.tflite"), num_threads=1)
interpreter_dog_emotion.allocate_tensors()
dog_emotion_input = (interpreter_dog_emotion.get_input_details()[0])
dog_emotion_output = (interpreter_dog_emotion.get_output_details()[0])

# -----------------------------
# PAWS-emotion_model - cat
# -----------------------------
interpreter_cat_emotion = Interpreter(model_path=str(MODEL_DIR/"paws_emotion_cat.tflite"), num_threads=1)
interpreter_cat_emotion.allocate_tensors()
cat_emotion_input = (interpreter_cat_emotion.get_input_details()[0])
cat_emotion_output = (interpreter_cat_emotion.get_output_details()[0])








    # ----------------------------------------------------------#
    #                                                           #
    #                                                           #
    #                 Species Classification                    #
    #                                                           #
    #                                                           #
    # ----------------------------------------------------------#


def examine_audio(waveform):

    #--------------
    # YAMNet inference
    # --------------------------------
    results = runner_yamnet(waveform=waveform)
    embeddings = results["embeddings"]

    #--------------
    # PAWS inference-species
    # --------------------------------
    dog_cat_probs = []

    for embedding in embeddings:
        class_input = np.expand_dims(embedding, axis=0).astype(np.float32)
        interpreter_paws.set_tensor(paws_input["index"], class_input)
        interpreter_paws.invoke()

        logits = interpreter_paws.get_tensor(paws_output["index"])[0]
        probabilites = 1.0 / (1.0 + np.exp(-logits)) # Using sigmoid activation function
        dog_cat_probs.append(probabilites)

    dog_cat_probs = np.asarray(dog_cat_probs, dtype=np.float32)
    average_dog_cat = np.mean(dog_cat_probs, axis=0)
    dog_prob = average_dog_cat[0]
    cat_prob = average_dog_cat[1]

    audio_results = {
                    "dog_prob": dog_prob,
                    "cat_prob": cat_prob,
                    "embeddings": embeddings
                    }

    return audio_results




    # ----------------------------------------------------------#
    #                                                           #
    #                                                           #
    #                 Emotion Classification                    #
    #                                                           #
    #                                                           #
    # ----------------------------------------------------------#


def get_emotion_embedding(audio_embeddings):
    mean_embedding = np.mean(audio_embeddings,axis=0)
    std_embedding = np.std(audio_embeddings,axis=0)
    recording_embedding = np.concatenate([mean_embedding,std_embedding])

    return recording_embedding

#--------------
# PAWS inference-emotion: dog
# --------------------------------

#if dog_prob>=0.8
def get_dog_emotion(audio_embeddings):

    embedding = get_emotion_embedding(audio_embeddings)

    class_input = np.expand_dims(embedding, axis=0).astype(np.float32)
    interpreter_dog_emotion.set_tensor(dog_emotion_input["index"], class_input)
    interpreter_dog_emotion.invoke()

    dog_emotion_probs = interpreter_dog_emotion.get_tensor(dog_emotion_output["index"])[0]

    dog_negative_prob = dog_emotion_probs[0]
    dog_nonnegative_prob = dog_emotion_probs[1]
    dog_emotion_results = {
                            "dog_negative_prob": dog_negative_prob,
                            "dog_nonnegative_prob": dog_nonnegative_prob
                            }

    return dog_emotion_results


#--------------
# PAWS inference-emotion: cat
# --------------------------------

#if cat_prob>=0.8
def get_cat_emotion(audio_embeddings):

    embedding = get_emotion_embedding(audio_embeddings)

    class_input = np.expand_dims(embedding, axis=0).astype(np.float32)
    interpreter_cat_emotion.set_tensor(cat_emotion_input["index"], class_input)
    interpreter_cat_emotion.invoke()

    cat_emotion_probs = interpreter_cat_emotion.get_tensor(cat_emotion_output["index"])[0]

    cat_negative_prob = cat_emotion_probs[0]
    cat_nonnegative_prob = cat_emotion_probs[1]
    cat_emotion_results = {
                            "cat_negative_prob": cat_negative_prob, 
                            "cat_nonnegative_prob": cat_nonnegative_prob
                            }

    return cat_emotion_results
